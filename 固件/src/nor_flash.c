#include "nor_flash.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "protocol.h"

_Static_assert(sizeof(nor_record_header_t) == 20u,
               "NOR log record header layout changed");
_Static_assert(sizeof(nor_config_header_t) == 16u,
               "NOR configuration header layout changed");

static node_status_t nor_read(nor_flash_t *flash,
                              uint32_t address,
                              uint8_t *data,
                              size_t length)
{
    return mx25r6435_read(&flash->device, address, data, length);
}

static node_status_t nor_program(nor_flash_t *flash,
                                 uint32_t address,
                                 const uint8_t *data,
                                 size_t length)
{
    return mx25r6435_program(&flash->device, address, data, length);
}

static node_status_t nor_erase_sector(nor_flash_t *flash, uint32_t address)
{
    return mx25r6435_erase_sector(&flash->device, address);
}

static bool is_erased(const uint8_t *data, size_t length)
{
    for (size_t index = 0u; index < length; ++index) {
        if (data[index] != 0xFFu) {
            return false;
        }
    }
    return true;
}

static bool is_internal_record_marker(uint16_t reserved)
{
    return reserved != NOR_RECORD_RESERVED_NORMAL;
}

static bool sequence_is_newer(uint32_t candidate, uint32_t reference)
{
    return (int32_t)(candidate - reference) > 0;
}

static bool valid_record_header(const nor_record_header_t *header)
{
    return header != NULL &&
           header->magic == NOR_FLASH_MAGIC &&
           header->length > 0u &&
           header->length <= NOR_FLASH_PAGE_BYTES - sizeof(*header) &&
           (header->reserved == NOR_RECORD_RESERVED_NORMAL ||
             is_internal_record_marker(header->reserved));
}

static bool log_partition_layout_is_valid(const nor_partition_t *partition)
{
    return partition != NULL && partition->length != 0u &&
           partition->length <= NOR_FLASH_TOTAL_BYTES &&
           partition->record_size >= sizeof(nor_record_header_t) &&
           partition->record_size <= NOR_FLASH_PAGE_BYTES &&
           partition->length % partition->record_size == 0u &&
           partition->start <= UINT32_MAX - partition->length &&
           partition->start <= NOR_FLASH_TOTAL_BYTES - partition->length;
}

static node_status_t read_valid_log_record(nor_flash_t *flash,
                                           const nor_partition_t *partition,
                                           uint32_t address,
                                           nor_record_header_t *header,
                                           uint8_t *raw_record)
{
    if (flash == NULL || partition == NULL || header == NULL ||
        raw_record == NULL || !log_partition_layout_is_valid(partition) ||
        address < partition->start ||
        address > partition->start + partition->length -
                       partition->record_size ||
        (address - partition->start) % partition->record_size != 0u) {
        return NODE_ERR_INVALID;
    }
    if (nor_read(flash, address, raw_record, partition->record_size) !=
        NODE_OK) {
        return NODE_ERR_IO;
    }

    memcpy(header, raw_record, sizeof(*header));
    if (is_erased(raw_record, sizeof(*header))) {
        return NODE_ERR_NOT_FOUND;
    }
    if (!valid_record_header(header) ||
        header->length > partition->record_size - sizeof(*header) ||
        node_crc16(raw_record + sizeof(*header), header->length) !=
            header->crc) {
        return NODE_ERR_CRC;
    }
    return NODE_OK;
}

static bool internal_marker_matches(uint16_t marker,
                                    uint32_t source_sequence)
{
    return marker == nor_flash_internal_marker(source_sequence) ||
           marker == nor_flash_legacy_internal_marker(source_sequence);
}

static bool record_headers_match(const nor_record_header_t *left,
                                 const nor_record_header_t *right)
{
    return left != NULL && right != NULL &&
           left->magic == right->magic &&
           left->type == right->type &&
           left->length == right->length &&
           left->sequence == right->sequence &&
           left->timestamp_or_sequence == right->timestamp_or_sequence &&
           left->crc == right->crc &&
           left->reserved == right->reserved;
}

static bool valid_config_header(const nor_config_header_t *header)
{
    return header != NULL &&
           header->magic == NOR_FLASH_MAGIC &&
           header->format_version == NODE_CONFIG_FORMAT_VERSION &&
           header->length == NODE_PAYLOAD_CONFIG_BYTES &&
           header->reserved == NOR_RECORD_RESERVED_NORMAL;
}

static uint16_t security_record_crc(const nor_security_record_t *record)
{
    return record == NULL
               ? 0u
               : node_crc16((const uint8_t *)record,
                            offsetof(nor_security_record_t, crc));
}

static bool valid_security_record(const nor_security_record_t *record)
{
    return record != NULL &&
           record->magic == NOR_SECURITY_MAGIC &&
           record->format_version == NOR_SECURITY_FORMAT_VERSION &&
           (record->flags & (uint16_t)~NOR_SECURITY_FLAG_DOWNLINK_VALID) == 0u &&
           record->next_tx_sequence != 0u &&
           record->reserved == NOR_RECORD_RESERVED_NORMAL &&
           record->crc == security_record_crc(record);
}

static const nor_partition_t default_partitions[NOR_PART_COUNT] = {
    [NOR_PART_METADATA] = {0x000000u, 0x001000u, 256u},
    [NOR_PART_CONFIG_A] = {0x001000u, 0x004000u, 256u},
    [NOR_PART_CONFIG_B] = {0x005000u, 0x004000u, 256u},
    [NOR_PART_LOG_A] = {0x010000u, 0x3F0000u, 256u},
    [NOR_PART_LOG_B] = {0x400000u, 0x3F0000u, 256u},
    [NOR_PART_SECURITY_A] = {0x7F0000u, 0x001000u, 256u},
    [NOR_PART_SECURITY_B] = {0x7F1000u, 0x001000u, 256u},
    [NOR_PART_DIAGNOSTIC] = {0x7F2000u, 0x006000u, 128u},
    [NOR_PART_UPGRADE] = {0x7F8000u, 0x008000u, 256u}
};

enum {
    NOR_LOG_SCAN_CHUNK_BYTES = NOR_FLASH_SECTOR_BYTES
};

static bool partition_layout_is_valid(const nor_partition_t *partitions)
{
    if (partitions == NULL) {
        return false;
    }

    for (size_t index = 0u; index < NOR_PART_COUNT; ++index) {
        const nor_partition_t *partition = &partitions[index];
        if (partition->length == 0u ||
            partition->length > NOR_FLASH_TOTAL_BYTES ||
            partition->record_size < sizeof(nor_record_header_t) ||
            partition->record_size > NOR_FLASH_PAGE_BYTES ||
            partition->start % NOR_FLASH_SECTOR_BYTES != 0u ||
            partition->length % NOR_FLASH_SECTOR_BYTES != 0u ||
            partition->length % partition->record_size != 0u ||
            partition->start > NOR_FLASH_TOTAL_BYTES - partition->length) {
            return false;
        }

        for (size_t other = 0u; other < index; ++other) {
            const nor_partition_t *previous = &partitions[other];
            uint32_t partition_end =
                partition->start + partition->length;
            uint32_t previous_end =
                previous->start + previous->length;
            if (partition->start < previous_end &&
                previous->start < partition_end) {
                return false;
            }
        }
    }
    return true;
}

static node_status_t scan_log_partition(nor_flash_t *flash,
                                        nor_partition_id_t partition,
                                        uint32_t *next_address,
                                        uint32_t *next_sequence,
                                        nor_record_header_t *last_record,
                                        bool *last_record_valid,
                                        uint32_t *record_count);
static node_status_t scan_security_metadata(nor_flash_t *flash);

static void advance_log_cursor(nor_flash_t *flash,
                               const nor_partition_t *partition,
                               uint32_t sequence)
{
    flash->next_log_address += partition->record_size;
    flash->next_log_sequence =
        sequence == UINT32_MAX ? 0u : sequence + 1u;
}

static node_status_t resolve_failed_log_program(
    nor_flash_t *flash,
    const nor_partition_t *partition,
    uint32_t address,
    uint32_t sequence)
{
    uint8_t raw[NOR_FLASH_PAGE_BYTES];
    if (nor_read(flash, address, raw, partition->record_size) != NODE_OK) {
        /*
         * The slot state is unknowable. Stop appending until a later probe
         * can rebuild the cursor from persistent contents.
         */
        flash->log_append_blocked = true;
        return NODE_ERR_IO;
    }
    if (!is_erased(raw, partition->record_size)) {
        /*
         * A failed program can still have changed any byte in the slot.
         * Never retry a non-erased slot because NOR programming cannot restore
         * cleared bits to one.
         */
        advance_log_cursor(flash, partition, sequence);
    }
    return NODE_ERR_IO;
}

static node_status_t erase_partition(nor_flash_t *flash,
                                     const nor_partition_t *partition)
{
    if (flash == NULL || partition == NULL ||
        partition->start % NOR_FLASH_SECTOR_BYTES != 0u ||
        partition->length % NOR_FLASH_SECTOR_BYTES != 0u) {
        return NODE_ERR_INVALID;
    }

    uint32_t sector_count = partition->length / NOR_FLASH_SECTOR_BYTES;
    for (uint32_t sector = 0u; sector < sector_count; ++sector) {
        uint32_t address =
            partition->start + sector * NOR_FLASH_SECTOR_BYTES;
        if (nor_erase_sector(flash, address) != NODE_OK) {
            return NODE_ERR_IO;
        }
    }
    return NODE_OK;
}

node_status_t nor_flash_init(nor_flash_t *flash, node_hal_t *hal)
{
    if (flash == NULL || hal == NULL || hal->spi_transfer == NULL) {
        return NODE_ERR_INVALID;
    }

    memset(flash, 0, sizeof(*flash));
    flash->hal = hal;
    if (mx25r6435_init(&flash->device, hal) != NODE_OK) {
        return NODE_ERR_INVALID;
    }

    memcpy(flash->partitions, default_partitions,
           sizeof(default_partitions));
    if (!partition_layout_is_valid(flash->partitions)) {
        return NODE_ERR_STATE;
    }

    flash->active_log_partition = NOR_PART_LOG_A;
    flash->active_config_partition = NOR_PART_CONFIG_A;
    flash->next_log_address = flash->partitions[NOR_PART_LOG_A].start;
    flash->next_log_sequence = 0u;
    flash->log_append_blocked = false;
    flash->config_generation = 0u;
    flash->last_log_record_valid = false;
    flash->active_config_payload_valid = false;
    flash->security_generation = 0u;
    flash->security_next_tx_sequence = 1u;
    flash->security_last_downlink_sequence = 0u;
    flash->security_downlink_identity_tag = 0u;
    flash->security_next_address =
        flash->partitions[NOR_PART_SECURITY_A].start;
    flash->security_active_partition = NOR_PART_SECURITY_A;
    flash->security_flags = 0u;
    flash->security_state_valid = false;
    flash->security_state_fault = false;
    flash->present = false;
    flash->ready = true;
    return NODE_OK;
}

node_status_t nor_flash_probe(nor_flash_t *flash)
{
    if (flash == NULL || !flash->ready) {
        return NODE_ERR_STATE;
    }

    node_status_t probe_status = mx25r6435_probe(&flash->device);
    if (probe_status != NODE_OK) {
        flash->present = false;
        return probe_status;
    }

    uint8_t probe[4] = {0u};
    if (nor_read(flash, flash->partitions[NOR_PART_METADATA].start,
                 probe, sizeof(probe)) != NODE_OK) {
        flash->present = false;
        return NODE_ERR_IO;
    }
    flash->present = true;

    uint32_t next_a = 0u;
    uint32_t seq_a = 0u;
    nor_record_header_t last_a;
    bool last_a_valid = false;
    uint32_t record_count_a = 0u;
    node_status_t status_a = scan_log_partition(
        flash, NOR_PART_LOG_A, &next_a, &seq_a, &last_a, &last_a_valid,
        &record_count_a);

    uint32_t next_b = 0u;
    uint32_t seq_b = 0u;
    nor_record_header_t last_b;
    bool last_b_valid = false;
    uint32_t record_count_b = 0u;
    node_status_t status_b = scan_log_partition(
        flash, NOR_PART_LOG_B, &next_b, &seq_b, &last_b, &last_b_valid,
        &record_count_b);

    if (status_a != NODE_OK && status_a != NODE_ERR_CRC) {
        return status_a;
    }
    if (status_b != NODE_OK && status_b != NODE_ERR_CRC) {
        return status_b;
    }

    flash->log_record_count[0] = record_count_a;
    flash->log_record_count[1] = record_count_b;
    flash->log_partition_has_records[0] = record_count_a != 0u;
    flash->log_partition_has_records[1] = record_count_b != 0u;

    bool choose_b = !last_a_valid && last_b_valid;
    if (last_a_valid && last_b_valid &&
        sequence_is_newer(last_b.sequence, last_a.sequence)) {
        choose_b = true;
    }
    if (choose_b) {
        flash->active_log_partition = NOR_PART_LOG_B;
        flash->next_log_address = next_b;
        flash->next_log_sequence = seq_b;
        flash->last_log_record = last_b;
        flash->last_log_record_valid = last_b_valid;
    } else {
        flash->active_log_partition = NOR_PART_LOG_A;
        flash->next_log_address = next_a;
        flash->next_log_sequence = seq_a;
        flash->last_log_record = last_a;
        flash->last_log_record_valid = last_a_valid;
    }
    node_status_t security_status = scan_security_metadata(flash);
    if (security_status == NODE_OK) {
        flash->log_append_blocked = false;
    }
    return security_status;
}

const nor_partition_t *nor_flash_get_partition(const nor_flash_t *flash,
                                               nor_partition_id_t partition)
{
    if (flash == NULL || !flash->ready || partition >= NOR_PART_COUNT) {
        return NULL;
    }
    return &flash->partitions[partition];
}

static node_status_t scan_log_partition(nor_flash_t *flash,
                                        nor_partition_id_t partition,
                                        uint32_t *next_address,
                                        uint32_t *next_sequence,
                                        nor_record_header_t *last_record,
                                        bool *last_record_valid,
                                        uint32_t *record_count)
{
    const nor_partition_t *layout = nor_flash_get_partition(flash, partition);
    if (layout == NULL || next_address == NULL || next_sequence == NULL ||
        last_record == NULL || last_record_valid == NULL ||
        record_count == NULL || partition < NOR_PART_LOG_A ||
        partition > NOR_PART_LOG_B) {
        return NODE_ERR_INVALID;
    }

    uint8_t partition_index = (uint8_t)(partition - NOR_PART_LOG_A);
    flash->latest_internal_record_valid[partition_index] = false;

    *next_address = layout->start;
    *next_sequence = 0u;
    *last_record_valid = false;
    *record_count = 0u;
    bool saw_corruption = false;

    if (layout->record_size > NOR_LOG_SCAN_CHUNK_BYTES) {
        return NODE_ERR_STATE;
    }
    size_t records_per_chunk =
        NOR_LOG_SCAN_CHUNK_BYTES / layout->record_size;
    if (records_per_chunk == 0u) {
        return NODE_ERR_STATE;
    }
    size_t chunk_bytes = records_per_chunk * layout->record_size;
    uint32_t partition_end = layout->start + layout->length;
    bool stop_scan = false;

    for (uint32_t chunk_address = layout->start;
         chunk_address < partition_end && !stop_scan;
         chunk_address += (uint32_t)chunk_bytes) {
        uint8_t chunk[NOR_LOG_SCAN_CHUNK_BYTES] = {0u};
        size_t read_bytes = partition_end - chunk_address;
        if (read_bytes > chunk_bytes) {
            read_bytes = chunk_bytes;
        }
        if (nor_read(flash, chunk_address, chunk, read_bytes) != NODE_OK) {
            return NODE_ERR_IO;
        }

        for (size_t offset = 0u;
             offset + layout->record_size <= read_bytes;
             offset += layout->record_size) {
            uint32_t address = chunk_address + (uint32_t)offset;
            const uint8_t *record = &chunk[offset];
            if (is_erased(record, sizeof(nor_record_header_t))) {
                stop_scan = true;
                break;
            }

            nor_record_header_t header;
            memcpy(&header, record, sizeof(header));
            if (!valid_record_header(&header) ||
                header.length > layout->record_size - sizeof(header) ||
                node_crc16(record + sizeof(header), header.length) !=
                    header.crc) {
                /*
                 * Do not program over a possibly partially programmed slot.
                 * Skip it, but continue scanning: a previous boot may have
                 * written valid records after this slot before resetting.
                 */
                *next_address = address + layout->record_size;
                saw_corruption = true;
                continue;
            }

            *next_address = address + layout->record_size;
            *last_record = header;
            *last_record_valid = true;
            ++*record_count;
            if (is_internal_record_marker(header.reserved)) {
                flash->latest_internal_record[partition_index] = header;
                flash->latest_internal_record_address[partition_index] =
                    address;
                flash->latest_internal_record_valid[partition_index] = true;
            }
            *next_sequence = header.sequence == UINT32_MAX
                                 ? 0u
                                 : header.sequence + 1u;
        }
    }
    return saw_corruption ? NODE_ERR_CRC : NODE_OK;
}

static node_status_t scan_security_metadata(nor_flash_t *flash)
{
    if (flash == NULL || !flash->ready) {
        return NODE_ERR_INVALID;
    }

    flash->security_generation = 0u;
    flash->security_next_tx_sequence = 1u;
    flash->security_last_downlink_sequence = 0u;
    flash->security_downlink_identity_tag = 0u;
    flash->security_flags = 0u;
    flash->security_state_valid = false;
    flash->security_active_partition = NOR_PART_SECURITY_A;
    flash->security_next_address =
        flash->partitions[NOR_PART_SECURITY_A].start;
    flash->security_state_fault = false;

    const nor_partition_id_t security_partitions[] = {
        NOR_PART_SECURITY_A, NOR_PART_SECURITY_B
    };
    bool partition_has_invalid_record[2] = {false, false};
    bool partition_has_trailing_invalid[2] = {false, false};
    bool partition_has_data[2] = {false, false};
    uint32_t partition_next_address[2] = {0u, 0u};
    int latest_partition_index = -1;

    for (size_t partition_index = 0u;
         partition_index < sizeof(security_partitions) /
                               sizeof(security_partitions[0]);
         ++partition_index) {
        const nor_partition_t *partition = nor_flash_get_partition(
            flash, security_partitions[partition_index]);
        if (partition == NULL ||
            partition->record_size < sizeof(nor_security_record_t) ||
            partition->record_size > NOR_FLASH_PAGE_BYTES) {
            return NODE_ERR_STATE;
        }

        uint32_t next_address = partition->start;
        bool valid_record_seen = false;
        bool invalid_since_last_valid = false;
        uint32_t partition_end = partition->start + partition->length;
        for (uint32_t address = partition->start;
             address <= partition_end - partition->record_size;
             address += partition->record_size) {
            uint8_t raw[NOR_FLASH_PAGE_BYTES];
            if (nor_read(flash, address, raw, partition->record_size) !=
                NODE_OK) {
                return NODE_ERR_IO;
            }
            if (is_erased(raw, sizeof(nor_security_record_t))) {
                break;
            }

            partition_has_data[partition_index] = true;
            next_address = address + partition->record_size;
            nor_security_record_t candidate;
            memcpy(&candidate, raw, sizeof(candidate));
            if (!valid_security_record(&candidate)) {
                partition_has_invalid_record[partition_index] = true;
                invalid_since_last_valid = true;
                continue;
            }

            valid_record_seen = true;
            invalid_since_last_valid = false;
            if (!flash->security_state_valid ||
                sequence_is_newer(candidate.generation,
                                  flash->security_generation)) {
                flash->security_generation = candidate.generation;
                flash->security_next_tx_sequence = candidate.next_tx_sequence;
                flash->security_last_downlink_sequence =
                    candidate.last_downlink_sequence;
                flash->security_downlink_identity_tag =
                    candidate.downlink_identity_tag;
                flash->security_flags = candidate.flags;
                flash->security_state_valid = true;
                flash->security_active_partition =
                    (uint8_t)security_partitions[partition_index];
                latest_partition_index = (int)partition_index;
            }
        }

        partition_next_address[partition_index] = next_address;
        partition_has_trailing_invalid[partition_index] =
            valid_record_seen && invalid_since_last_valid;
    }

    if (!flash->security_state_valid) {
        if (partition_has_data[0] || partition_has_data[1]) {
            /*
             * There is no trustworthy state from which a nonce can safely be
             * continued. Keep LoRaWAN blocked instead of starting at one.
             */
            flash->security_state_fault = true;
        }
        return NODE_OK;
    }

    if (latest_partition_index < 0 ||
        partition_has_trailing_invalid[latest_partition_index]) {
        flash->security_state_fault = true;
        return NODE_OK;
    }

    /*
     * A failed write in the inactive A/B sector is recoverable because the
     * other sector still contains the latest verified state. Erase only the
     * inactive damaged sector; never erase the sector selected above during
     * recovery.
     */
    for (size_t partition_index = 0u;
         partition_index < sizeof(security_partitions) /
                               sizeof(security_partitions[0]);
         ++partition_index) {
        if ((int)partition_index == latest_partition_index ||
            !partition_has_invalid_record[partition_index]) {
            continue;
        }
        const nor_partition_t *partition = nor_flash_get_partition(
            flash, security_partitions[partition_index]);
        if (erase_partition(flash, partition) != NODE_OK) {
            flash->security_state_fault = true;
            return NODE_OK;
        }
        partition_next_address[partition_index] = partition->start;
    }

    flash->security_next_address =
        partition_next_address[latest_partition_index];
    return NODE_OK;
}

static node_status_t save_security_state(nor_flash_t *flash,
                                         uint32_t next_tx_sequence,
                                         uint16_t flags,
                                         uint32_t last_downlink_sequence,
                                         uint32_t downlink_identity_tag)
{
    if (flash == NULL || !flash->ready || flash->security_state_fault) {
        return NODE_ERR_INVALID;
    }

    const nor_partition_t *partition = nor_flash_get_partition(
        flash, (nor_partition_id_t)flash->security_active_partition);
    const nor_partition_t *alternate = nor_flash_get_partition(
        flash, flash->security_active_partition == NOR_PART_SECURITY_A
                   ? NOR_PART_SECURITY_B
                   : NOR_PART_SECURITY_A);
    if (partition == NULL ||
        alternate == NULL ||
        partition->record_size < sizeof(nor_security_record_t) ||
        partition->record_size > NOR_FLASH_PAGE_BYTES) {
        return NODE_ERR_STATE;
    }

    uint32_t next_address = flash->security_next_address;
    uint32_t partition_end = partition->start + partition->length;
    if (next_address > partition_end ||
        partition_end - next_address < partition->record_size) {
        /*
         * Commit into the alternate sector first. The currently active sector
         * remains a rollback point if erase/program/verify loses power.
         */
        if (erase_partition(flash, alternate) != NODE_OK) {
            return NODE_ERR_IO;
        }
        partition = alternate;
        next_address = partition->start;
    }

    if (flash->security_state_valid &&
        flash->security_generation == UINT32_MAX) {
        return NODE_ERR_FULL;
    }
    nor_security_record_t record = {
        .magic = NOR_SECURITY_MAGIC,
        .format_version = NOR_SECURITY_FORMAT_VERSION,
        .flags = flags,
        .generation = flash->security_state_valid &&
                              flash->security_generation != UINT32_MAX
                          ? flash->security_generation + 1u
                          : 1u,
        .next_tx_sequence = next_tx_sequence,
        .last_downlink_sequence = last_downlink_sequence,
        .downlink_identity_tag = downlink_identity_tag,
        .crc = 0u,
        .reserved = NOR_RECORD_RESERVED_NORMAL
    };
    record.crc = security_record_crc(&record);

    uint8_t raw[NOR_FLASH_PAGE_BYTES];
    memset(raw, 0xFF, sizeof(raw));
    memcpy(raw, &record, sizeof(record));
    if (nor_program(flash, next_address, raw, partition->record_size) !=
        NODE_OK) {
        return NODE_ERR_IO;
    }

    uint8_t verify[NOR_FLASH_PAGE_BYTES];
    if (nor_read(flash, next_address, verify, partition->record_size) !=
            NODE_OK ||
        memcmp(raw, verify, partition->record_size) != 0) {
        return NODE_ERR_CRC;
    }

    flash->security_generation = record.generation;
    flash->security_next_tx_sequence = record.next_tx_sequence;
    flash->security_last_downlink_sequence = record.last_downlink_sequence;
    flash->security_downlink_identity_tag = record.downlink_identity_tag;
    flash->security_flags = record.flags;
    flash->security_state_valid = true;
    flash->security_state_fault = false;
    flash->security_active_partition =
        partition == alternate
            ? (uint8_t)(flash->security_active_partition ==
                                NOR_PART_SECURITY_A
                            ? NOR_PART_SECURITY_B
                            : NOR_PART_SECURITY_A)
            : flash->security_active_partition;
    flash->security_next_address = next_address + partition->record_size;
    return NODE_OK;
}

node_status_t nor_flash_load_config(nor_flash_t *flash,
                                    node_config_t *config,
                                    bool *loaded)
{
    if (flash == NULL || !flash->ready || config == NULL || loaded == NULL) {
        return NODE_ERR_INVALID;
    }

    *loaded = false;
    flash->active_config_payload_valid = false;
    uint32_t best_generation = 0u;
    uint8_t best_partition = NOR_PART_CONFIG_A;
    node_config_t best_config;

    for (uint8_t partition_id = NOR_PART_CONFIG_A;
         partition_id <= NOR_PART_CONFIG_B;
         ++partition_id) {
        const nor_partition_t *partition =
            nor_flash_get_partition(flash, (nor_partition_id_t)partition_id);
        uint8_t data[sizeof(nor_config_header_t) +
                     NODE_PAYLOAD_CONFIG_BYTES];
        if (partition == NULL ||
            sizeof(data) > partition->length ||
            nor_read(flash, partition->start, data, sizeof(data)) != NODE_OK) {
            return NODE_ERR_IO;
        }
        if (is_erased(data, sizeof(nor_config_header_t))) {
            continue;
        }

        nor_config_header_t header;
        memcpy(&header, data, sizeof(header));
        if (!valid_config_header(&header) ||
            node_crc16(data + sizeof(header), header.length) !=
                header.crc) {
            continue;
        }

        node_config_t candidate;
        if (node_payload_decode_config(data + sizeof(header), header.length,
                                       &candidate) != NODE_OK) {
            continue;
        }
        if (!*loaded ||
            (int32_t)(header.generation - best_generation) > 0) {
            best_generation = header.generation;
            best_partition = partition_id;
            best_config = candidate;
            memcpy(flash->active_config_payload, data + sizeof(header),
                   NODE_PAYLOAD_CONFIG_BYTES);
            flash->active_config_payload_valid = true;
            *loaded = true;
        }
    }

    if (!*loaded) {
        return NODE_ERR_NOT_FOUND;
    }

    flash->config_generation = best_generation;
    flash->active_config_partition = best_partition;
    *config = best_config;
    return NODE_OK;
}

node_status_t nor_flash_save_config(nor_flash_t *flash,
                                    const node_config_t *config)
{
    if (flash == NULL || !flash->ready || config == NULL ||
        !node_config_validate(config)) {
        return NODE_ERR_INVALID;
    }

    uint8_t payload[NODE_PAYLOAD_CONFIG_BYTES];
    size_t payload_length = 0u;
    if (node_payload_encode_config(config, payload, sizeof(payload),
                                    &payload_length) != NODE_OK) {
        return NODE_ERR_INVALID;
    }
    if (flash->active_config_payload_valid &&
        payload_length == NODE_PAYLOAD_CONFIG_BYTES &&
        memcmp(flash->active_config_payload, payload, payload_length) == 0) {
        return NODE_OK;
    }

    uint8_t target = flash->active_config_partition == NOR_PART_CONFIG_A
                         ? NOR_PART_CONFIG_B
                         : NOR_PART_CONFIG_A;
    const nor_partition_t *partition =
        nor_flash_get_partition(flash, (nor_partition_id_t)target);
    if (partition == NULL ||
        sizeof(nor_config_header_t) + payload_length > partition->length) {
        return NODE_ERR_STATE;
    }
    if (erase_partition(flash, partition) != NODE_OK) {
        return NODE_ERR_IO;
    }

    nor_config_header_t header = {
        .magic = NOR_FLASH_MAGIC,
        .format_version = NODE_CONFIG_FORMAT_VERSION,
        .length = (uint16_t)payload_length,
        .generation = flash->config_generation == UINT32_MAX
                           ? 0u
                           : flash->config_generation + 1u,
        .crc = node_crc16(payload, payload_length),
        .reserved = NOR_RECORD_RESERVED_NORMAL
    };
    uint8_t record[sizeof(header) + NODE_PAYLOAD_CONFIG_BYTES];
    memset(record, 0xFF, sizeof(record));
    memcpy(record, &header, sizeof(header));
    memcpy(record + sizeof(header), payload, payload_length);
    size_t record_length = sizeof(header) + payload_length;
    if (nor_program(flash, partition->start, record, record_length) !=
        NODE_OK) {
        return NODE_ERR_IO;
    }

    uint8_t verify[sizeof(record)];
    if (nor_read(flash, partition->start, verify, record_length) != NODE_OK) {
        return NODE_ERR_IO;
    }
    if (memcmp(record, verify, record_length) != 0) {
        return NODE_ERR_CRC;
    }

    flash->config_generation = header.generation;
    flash->active_config_partition = target;
    memcpy(flash->active_config_payload, payload, payload_length);
    flash->active_config_payload_valid = true;
    return NODE_OK;
}

node_status_t nor_flash_read(nor_flash_t *flash,
                             uint32_t address,
                             uint8_t *data,
                             size_t length)
{
    if (flash == NULL || !flash->ready || data == NULL || length == 0u) {
        return NODE_ERR_INVALID;
    }
    return nor_read(flash, address, data, length);
}

static node_status_t nor_flash_append_record(nor_flash_t *flash,
                                             uint16_t type,
                                             uint16_t reserved,
                                             uint32_t timestamp_or_sequence,
                                             const uint8_t *payload,
                                             uint16_t length)
{
    if (flash == NULL || !flash->ready || payload == NULL || length == 0u ||
        flash->log_append_blocked ||
        flash->active_log_partition < NOR_PART_LOG_A ||
        flash->active_log_partition > NOR_PART_LOG_B) {
        return flash != NULL && flash->log_append_blocked ? NODE_ERR_STATE
                                                          : NODE_ERR_INVALID;
    }

    const nor_partition_t *partition =
        &flash->partitions[flash->active_log_partition];
    if (partition->record_size < sizeof(nor_record_header_t) ||
        length > partition->record_size - sizeof(nor_record_header_t)) {
        return NODE_ERR_INVALID;
    }

    uint32_t partition_end = partition->start + partition->length;
    if (flash->next_log_address > partition_end ||
        partition_end - flash->next_log_address < partition->record_size) {
        uint8_t target = flash->active_log_partition == NOR_PART_LOG_A
                             ? NOR_PART_LOG_B
                             : NOR_PART_LOG_A;
        node_status_t status =
            erase_partition(flash, &flash->partitions[target]);
        if (status != NODE_OK) {
            return status;
        }
        flash->active_log_partition = target;
        partition = &flash->partitions[target];
        flash->next_log_address = partition->start;
        flash->last_log_record_valid = false;
        flash->log_record_count[target - NOR_PART_LOG_A] = 0u;
        flash->log_partition_has_records[target - NOR_PART_LOG_A] = false;
        flash->latest_internal_record_valid[target - NOR_PART_LOG_A] = false;
    }

    nor_record_header_t header = {
        .magic = NOR_FLASH_MAGIC,
        .type = type,
        .length = length,
        .sequence = flash->next_log_sequence,
        .timestamp_or_sequence = timestamp_or_sequence,
        .crc = node_crc16(payload, length),
        .reserved = reserved
    };
    uint8_t record[NOR_FLASH_PAGE_BYTES];
    memset(record, 0xFF, sizeof(record));
    memcpy(record, &header, sizeof(header));
    memcpy(record + sizeof(header), payload, length);

    if (nor_program(flash, flash->next_log_address, record,
                    partition->record_size) != NODE_OK) {
        /*
         * A failed page-program may have left a partially programmed slot.
         * Inspect the whole slot: a genuinely erased slot can be retried,
         * while any programmed byte must be abandoned.
         */
        return resolve_failed_log_program(
            flash, partition, flash->next_log_address, header.sequence);
    }

    /*
     * Programming success only proves that the driver completed its command.
     * Read the complete slot back before publishing the record in RAM. This
     * catches silent data corruption and makes reboot-time sequence recovery
     * agree with the in-memory state.
     */
    uint8_t verify[NOR_FLASH_PAGE_BYTES];
    if (nor_read(flash, flash->next_log_address, verify,
                 partition->record_size) != NODE_OK) {
        flash->log_append_blocked = true;
        return NODE_ERR_IO;
    }
    if (memcmp(record, verify, partition->record_size) != 0) {
        advance_log_cursor(flash, partition, header.sequence);
        return NODE_ERR_CRC;
    }

    uint8_t partition_index =
        (uint8_t)(flash->active_log_partition - NOR_PART_LOG_A);
    flash->last_log_record = header;
    flash->last_log_record_valid = true;
    ++flash->log_record_count[partition_index];
    flash->log_partition_has_records[partition_index] = true;
    if (is_internal_record_marker(header.reserved)) {
        flash->latest_internal_record[partition_index] = header;
        flash->latest_internal_record_address[partition_index] =
            flash->next_log_address;
        flash->latest_internal_record_valid[partition_index] = true;
    }
    advance_log_cursor(flash, partition, header.sequence);
    return NODE_OK;
}

node_status_t nor_flash_append(nor_flash_t *flash,
                               uint16_t type,
                               uint32_t timestamp_or_sequence,
                               const uint8_t *payload,
                               uint16_t length)
{
    return nor_flash_append_record(
        flash, type, NOR_RECORD_RESERVED_NORMAL, timestamp_or_sequence,
        payload, length);
}

node_status_t nor_flash_read_log_cursor(nor_flash_t *flash,
                                        uint32_t cursor,
                                        nor_record_header_t *header,
                                        uint8_t *payload,
                                        size_t payload_capacity,
                                        uint32_t *next_cursor,
                                        bool *end_of_log)
{
    if (flash == NULL || !flash->ready || header == NULL ||
        next_cursor == NULL || end_of_log == NULL) {
        return NODE_ERR_INVALID;
    }

    memset(header, 0, sizeof(*header));
    *next_cursor = cursor;
    *end_of_log = true;
    if (flash->active_log_partition < NOR_PART_LOG_A ||
        flash->active_log_partition > NOR_PART_LOG_B) {
        return NODE_ERR_STATE;
    }
    if (cursor == UINT32_MAX) {
        return NODE_OK;
    }

    uint32_t total_record_count = flash->log_record_count[0] +
                                  flash->log_record_count[1];
    if (cursor >= total_record_count) {
        return NODE_OK;
    }

    /* The active partition is newer after the normal A/B rotation policy. */
    nor_partition_id_t order[2] = {
        flash->active_log_partition == NOR_PART_LOG_A ? NOR_PART_LOG_B
                                                       : NOR_PART_LOG_A,
        (nor_partition_id_t)flash->active_log_partition
    };
    uint32_t valid_index = 0u;

    for (size_t order_index = 0u; order_index < 2u; ++order_index) {
        uint8_t partition_index =
            (uint8_t)(order[order_index] - NOR_PART_LOG_A);
        if (!flash->log_partition_has_records[partition_index]) {
            continue;
        }
        const nor_partition_t *partition =
            nor_flash_get_partition(flash, order[order_index]);
        if (!log_partition_layout_is_valid(partition)) {
            return NODE_ERR_STATE;
        }

        for (uint32_t offset = 0u;
             offset <= partition->length - partition->record_size;
             offset += partition->record_size) {
            uint32_t address = partition->start + offset;
            uint8_t raw_record[NOR_FLASH_PAGE_BYTES];
            nor_record_header_t candidate;
            node_status_t status = read_valid_log_record(
                flash, partition, address, &candidate, raw_record);
            if (status == NODE_ERR_NOT_FOUND || status == NODE_ERR_CRC) {
                /* An erased or damaged slot is not a logical record. */
                continue;
            }
            if (status != NODE_OK) {
                return status;
            }
            if (valid_index != cursor) {
                ++valid_index;
                continue;
            }

            if (candidate.length > payload_capacity ||
                (candidate.length > 0u && payload == NULL)) {
                return NODE_ERR_INVALID;
            }
            *header = candidate;
            memcpy(payload, raw_record + sizeof(candidate), candidate.length);
            *next_cursor = cursor + 1u;
            *end_of_log = false;
            return NODE_OK;
        }
    }

    return NODE_OK;
}

node_status_t nor_flash_append_from_internal(nor_flash_t *flash,
                                             uint16_t type,
                                             uint32_t source_sequence,
                                             uint32_t timestamp_or_sequence,
                                             const uint8_t *payload,
                                             uint16_t length)
{
    if (flash == NULL || !flash->ready || payload == NULL || length == 0u ||
        length > NOR_FLASH_PAGE_BYTES - sizeof(nor_record_header_t)) {
        return NODE_ERR_INVALID;
    }

    uint16_t marker = nor_flash_internal_marker(source_sequence);
    uint16_t payload_crc = node_crc16(payload, length);
    /*
     * This is the reset-retry case: the NOR program completed, but the MCU
     * reset before internal_flash_log_clear() ran. The boot scan caches the
     * latest internal record independently of later normal records, so this
     * retry check remains constant-time as NOR history grows.
     */
    nor_record_header_t candidate;
    bool found = false;
    node_status_t status =
        nor_flash_find_latest_internal_record(flash, &candidate, &found);
    if (status != NODE_OK) {
        return status;
    }
    if (found &&
        internal_marker_matches(candidate.reserved, source_sequence) &&
        candidate.type == type && candidate.length == length &&
        candidate.timestamp_or_sequence == timestamp_or_sequence &&
        candidate.crc == payload_crc) {
        return NODE_OK;
    }

    return nor_flash_append_record(flash, type, marker,
                                   timestamp_or_sequence, payload, length);
}

static int latest_internal_cache_index(const nor_flash_t *flash)
{
    int latest = -1;
    for (size_t index = 0u; index < 2u; ++index) {
        if (!flash->latest_internal_record_valid[index]) {
            continue;
        }
        if (latest < 0 ||
            sequence_is_newer(flash->latest_internal_record[index].sequence,
                              flash->latest_internal_record[latest].sequence)) {
            latest = (int)index;
        }
    }
    return latest;
}

static node_status_t rebuild_latest_internal_cache(nor_flash_t *flash)
{
    flash->latest_internal_record_valid[0] = false;
    flash->latest_internal_record_valid[1] = false;

    for (nor_partition_id_t partition_id = NOR_PART_LOG_A;
         partition_id <= NOR_PART_LOG_B; ++partition_id) {
        const nor_partition_t *partition =
            nor_flash_get_partition(flash, partition_id);
        if (partition == NULL) {
            return NODE_ERR_STATE;
        }
        uint8_t partition_index =
            (uint8_t)(partition_id - NOR_PART_LOG_A);
        for (uint32_t address = partition->start;
             address <= partition->start + partition->length -
                            partition->record_size;
             address += partition->record_size) {
            uint8_t raw_record[NOR_FLASH_PAGE_BYTES];
            nor_record_header_t candidate;
            node_status_t status = read_valid_log_record(
                flash, partition, address, &candidate, raw_record);
            if (status == NODE_ERR_NOT_FOUND) {
                break;
            }
            if (status == NODE_ERR_CRC) {
                continue;
            }
            if (status != NODE_OK) {
                flash->latest_internal_record_valid[0] = false;
                flash->latest_internal_record_valid[1] = false;
                return status;
            }
            if (!is_internal_record_marker(candidate.reserved)) {
                continue;
            }
            flash->latest_internal_record[partition_index] = candidate;
            flash->latest_internal_record_address[partition_index] = address;
            flash->latest_internal_record_valid[partition_index] = true;
        }
    }
    return NODE_OK;
}

node_status_t nor_flash_find_latest_internal_record(
    nor_flash_t *flash,
    nor_record_header_t *record,
    bool *found)
{
    if (flash == NULL || !flash->ready || record == NULL || found == NULL) {
        return NODE_ERR_INVALID;
    }

    *found = false;
    memset(record, 0, sizeof(*record));

    int latest = latest_internal_cache_index(flash);
    if (latest < 0) {
        return NODE_OK;
    }

    nor_partition_id_t partition_id =
        (nor_partition_id_t)(NOR_PART_LOG_A + latest);
    const nor_partition_t *partition =
        nor_flash_get_partition(flash, partition_id);
    if (partition == NULL) {
        return NODE_ERR_STATE;
    }

    uint8_t raw_record[NOR_FLASH_PAGE_BYTES];
    nor_record_header_t candidate;
    node_status_t status = read_valid_log_record(
        flash, partition, flash->latest_internal_record_address[latest],
        &candidate, raw_record);
    if (status == NODE_OK &&
        is_internal_record_marker(candidate.reserved) &&
        record_headers_match(&candidate,
                             &flash->latest_internal_record[latest])) {
        *record = candidate;
        *found = true;
        return NODE_OK;
    }
    if (status != NODE_ERR_NOT_FOUND && status != NODE_ERR_CRC &&
        status != NODE_OK) {
        return status;
    }

    status = rebuild_latest_internal_cache(flash);
    if (status != NODE_OK) {
        return status;
    }
    latest = latest_internal_cache_index(flash);
    if (latest >= 0) {
        *record = flash->latest_internal_record[latest];
        *found = true;
    }
    return NODE_OK;
}

node_status_t nor_flash_reserve_tx_sequences(nor_flash_t *flash,
                                             uint32_t count,
                                             uint32_t *first_sequence)
{
    if (flash == NULL || !flash->ready || count == 0u ||
        first_sequence == NULL) {
        return NODE_ERR_INVALID;
    }
    if (flash->security_state_fault) {
        return NODE_ERR_STATE;
    }
    if (!flash->security_state_valid) {
        node_status_t status = scan_security_metadata(flash);
        if (status != NODE_OK) {
            return status;
        }
    }

    uint32_t first = flash->security_next_tx_sequence;
    /*
     * The stored value is the first sequence after the last reserved block.
     * Do not allow the reservation to wrap: a wrapped value would make a
     * reboot reuse a nonce even though the write itself succeeded.
     */
    if (first == 0u || count > UINT32_MAX - first) {
        return NODE_ERR_FULL;
    }
    uint32_t next = first + count;
    node_status_t status = save_security_state(
        flash, next, flash->security_flags,
        flash->security_last_downlink_sequence,
        flash->security_downlink_identity_tag);
    if (status != NODE_OK) {
        return status;
    }
    *first_sequence = first;
    return NODE_OK;
}

node_status_t nor_flash_accept_downlink_sequence(nor_flash_t *flash,
                                                  uint32_t identity_tag,
                                                  uint32_t sequence)
{
    if (flash == NULL || !flash->ready || identity_tag == 0u) {
        return NODE_ERR_INVALID;
    }
    if (flash->security_state_fault) {
        return NODE_ERR_STATE;
    }
    if (!flash->security_state_valid) {
        node_status_t status = scan_security_metadata(flash);
        if (status != NODE_OK) {
            return status;
        }
    }

    bool same_identity =
        (flash->security_flags & NOR_SECURITY_FLAG_DOWNLINK_VALID) != 0u &&
        flash->security_downlink_identity_tag == identity_tag;
    if (same_identity) {
        /*
         * Downlink sequence wrap is deliberately fail-closed. Once the
         * identity has consumed UINT32_MAX, accepting zero would make an old
         * captured frame indistinguishable from a post-wrap frame.
         */
        if (sequence < flash->security_last_downlink_sequence) {
            return NODE_ERR_FULL;
        }
        if (!sequence_is_newer(sequence,
                               flash->security_last_downlink_sequence)) {
            return NODE_ERR_STATE;
        }
    }

    uint16_t flags =
        (uint16_t)(flash->security_flags | NOR_SECURITY_FLAG_DOWNLINK_VALID);
    return save_security_state(
        flash, flash->security_next_tx_sequence, flags, sequence,
        identity_tag);
}

node_status_t nor_flash_validate_downlink_identity(nor_flash_t *flash,
                                                   uint32_t identity_tag,
                                                   bool *matches)
{
    if (flash == NULL || !flash->ready || identity_tag == 0u ||
        matches == NULL) {
        return NODE_ERR_INVALID;
    }
    if (flash->security_state_fault) {
        return NODE_ERR_STATE;
    }
    if (!flash->security_state_valid) {
        node_status_t status = scan_security_metadata(flash);
        if (status != NODE_OK) {
            return status;
        }
    }
    if (flash->security_state_fault) {
        return NODE_ERR_STATE;
    }

    /*
     * A device that has never accepted a state-changing downlink has no
     * replay identity yet. The first authenticated request establishes it.
     */
    *matches = !flash->security_state_valid ||
               (flash->security_flags & NOR_SECURITY_FLAG_DOWNLINK_VALID) == 0u ||
               flash->security_downlink_identity_tag == identity_tag;
    return NODE_OK;
}

node_status_t nor_flash_set_downlink_identity(nor_flash_t *flash,
                                              uint32_t identity_tag,
                                              uint32_t last_sequence)
{
    if (flash == NULL || !flash->ready || identity_tag == 0u) {
        return NODE_ERR_INVALID;
    }
    if (flash->security_state_fault) {
        return NODE_ERR_STATE;
    }
    if (!flash->security_state_valid) {
        node_status_t status = scan_security_metadata(flash);
        if (status != NODE_OK) {
            return status;
        }
    }
    uint16_t flags =
        (uint16_t)(flash->security_flags | NOR_SECURITY_FLAG_DOWNLINK_VALID);
    return save_security_state(flash, flash->security_next_tx_sequence, flags,
                               last_sequence, identity_tag);
}

node_status_t nor_flash_restore_downlink_state(nor_flash_t *flash,
                                               uint16_t flags,
                                               uint32_t identity_tag,
                                               uint32_t last_sequence)
{
    if (flash == NULL || !flash->ready ||
        (flags & (uint16_t)~NOR_SECURITY_FLAG_DOWNLINK_VALID) != 0u ||
        ((flags & NOR_SECURITY_FLAG_DOWNLINK_VALID) != 0u &&
         identity_tag == 0u)) {
        return NODE_ERR_INVALID;
    }
    if (flash->security_state_fault) {
        return NODE_ERR_STATE;
    }
    if (!flash->security_state_valid) {
        node_status_t status = scan_security_metadata(flash);
        if (status != NODE_OK) {
            return status;
        }
    }
    return save_security_state(flash, flash->security_next_tx_sequence, flags,
                               last_sequence, identity_tag);
}
