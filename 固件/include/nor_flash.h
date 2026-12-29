#ifndef NOR_FLASH_H
#define NOR_FLASH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hal_port.h"
#include "mx25r6435.h"
#include "node_config.h"
#include "protocol.h"
#include "node_types.h"

#define NOR_FLASH_TOTAL_BYTES MX25R6435_TOTAL_BYTES
#define NOR_FLASH_SECTOR_BYTES MX25R6435_SECTOR_BYTES
#define NOR_FLASH_PAGE_BYTES MX25R6435_PAGE_BYTES
#define NOR_FLASH_MAGIC 0x4E4F4445u
#define NOR_RECORD_RESERVED_NORMAL 0xFFFFu
/* Legacy marker prefix retained so records written by older firmware remain
 * recognizable after the marker field was expanded. */
#define NOR_RECORD_RESERVED_INTERNAL 0x8000u
/* 0xFFFF is reserved for normal records; all other 16-bit values are valid
 * migration markers. The source sequence is still cyclic, but the marker
 * space is maximized so short-lived internal log sequences do not alias. */
#define NOR_RECORD_INTERNAL_SEQUENCE_MODULUS 0xFFFFu
#define NOR_SECURITY_MAGIC 0x53454355u
#define NOR_SECURITY_FORMAT_VERSION 1u
#define NOR_SECURITY_FLAG_DOWNLINK_VALID (1u << 0)
#define NOR_SECURITY_RECORD_BYTES 32u

static inline uint16_t nor_flash_internal_marker(uint32_t source_sequence)
{
    return (uint16_t)(source_sequence % NOR_RECORD_INTERNAL_SEQUENCE_MODULUS);
}

static inline uint16_t nor_flash_legacy_internal_marker(uint32_t source_sequence)
{
    return (uint16_t)(NOR_RECORD_RESERVED_INTERNAL |
                      (source_sequence % 0x7FFFu));
}

typedef enum {
    NOR_PART_METADATA = 0,
    NOR_PART_CONFIG_A,
    NOR_PART_CONFIG_B,
    NOR_PART_LOG_A,
    NOR_PART_LOG_B,
    NOR_PART_SECURITY_A,
    NOR_PART_SECURITY_B,
    NOR_PART_DIAGNOSTIC,
    NOR_PART_UPGRADE,
    NOR_PART_COUNT
} nor_partition_id_t;

typedef struct {
    uint32_t start;
    uint32_t length;
    uint32_t record_size;
} nor_partition_t;

typedef struct {
    uint32_t magic;
    uint16_t type;
    uint16_t length;
    uint32_t sequence;
    uint32_t timestamp_or_sequence;
    uint16_t crc;
    uint16_t reserved;
} nor_record_header_t;

/*
 * Security state is append-only in the metadata sector. A record is written
 * once per boot reservation and once per accepted state-changing LoRaWAN
 * downlink, so frame TX counters never need a NOR write for every packet.
 */
typedef struct {
    uint32_t magic;
    uint16_t format_version;
    uint16_t flags;
    uint32_t generation;
    uint32_t next_tx_sequence;
    uint32_t last_downlink_sequence;
    uint32_t downlink_identity_tag;
    uint16_t crc;
    uint16_t reserved;
} nor_security_record_t;

_Static_assert(sizeof(nor_security_record_t) == 28u,
               "NOR security record layout changed");

typedef struct nor_flash {
    node_hal_t *hal;
    mx25r6435_t device;
    nor_partition_t partitions[NOR_PART_COUNT];
    uint32_t next_log_sequence;
    uint32_t next_log_address;
    uint32_t log_record_count[2];
    bool log_append_blocked;
    bool log_partition_has_records[2];
    nor_record_header_t latest_internal_record[2];
    uint32_t latest_internal_record_address[2];
    bool latest_internal_record_valid[2];
    uint32_t config_generation;
    uint8_t active_log_partition;
    uint8_t active_config_partition;
    uint8_t active_config_payload[NODE_PAYLOAD_CONFIG_BYTES];
    nor_record_header_t last_log_record;
    bool last_log_record_valid;
    bool active_config_payload_valid;
    uint32_t security_generation;
    uint32_t security_next_tx_sequence;
    uint32_t security_last_downlink_sequence;
    uint32_t security_downlink_identity_tag;
    uint32_t security_next_address;
    uint8_t security_active_partition;
    uint16_t security_flags;
    bool security_state_valid;
    bool security_state_fault;
    bool present;
    bool ready;
} nor_flash_t;

typedef struct {
    uint32_t magic;
    uint16_t format_version;
    uint16_t length;
    uint32_t generation;
    uint16_t crc;
    uint16_t reserved;
} nor_config_header_t;

node_status_t nor_flash_init(nor_flash_t *flash, node_hal_t *hal);
node_status_t nor_flash_probe(nor_flash_t *flash);
const nor_partition_t *nor_flash_get_partition(const nor_flash_t *flash,
                                               nor_partition_id_t partition);
node_status_t nor_flash_load_config(nor_flash_t *flash,
                                    node_config_t *config,
                                    bool *loaded);
node_status_t nor_flash_save_config(nor_flash_t *flash,
                                    const node_config_t *config);
node_status_t nor_flash_append(nor_flash_t *flash,
                               uint16_t type,
                               uint32_t timestamp_or_sequence,
                               const uint8_t *payload,
                               uint16_t length);
/*
 * Read one record using a logical zero-based cursor across both retained log
 * partitions. The older partition is visited before the active partition;
 * erased, partially programmed, malformed, and CRC-invalid slots do not
 * consume cursor values. On a record, end_of_log is false and next_cursor is
 * cursor + 1. For an empty log or cursor at/after the last valid record, the
 * function returns NODE_OK with end_of_log true and leaves next_cursor equal
 * to cursor. The output header is cleared for the end-of-log case.
 */
node_status_t nor_flash_read_log_cursor(nor_flash_t *flash,
                                        uint32_t cursor,
                                        nor_record_header_t *header,
                                        uint8_t *payload,
                                        size_t payload_capacity,
                                        uint32_t *next_cursor,
                                        bool *end_of_log);
/*
 * Append a record migrated from the internal Flash log. The source sequence
 * is retained in the NOR header so a reset between the NOR write and the
 * internal Flash erase can be retried idempotently.
 */
node_status_t nor_flash_append_from_internal(nor_flash_t *flash,
                                             uint16_t type,
                                             uint32_t source_sequence,
                                             uint32_t timestamp_or_sequence,
                                             const uint8_t *payload,
                                             uint16_t length);
node_status_t nor_flash_find_latest_internal_record(
    nor_flash_t *flash,
    nor_record_header_t *record,
    bool *found);
node_status_t nor_flash_read(nor_flash_t *flash,
                             uint32_t address,
                             uint8_t *data,
                             size_t length);
node_status_t nor_flash_reserve_tx_sequences(nor_flash_t *flash,
                                             uint32_t count,
                                             uint32_t *first_sequence);
node_status_t nor_flash_accept_downlink_sequence(nor_flash_t *flash,
                                                  uint32_t identity_tag,
                                                  uint32_t sequence);
node_status_t nor_flash_validate_downlink_identity(nor_flash_t *flash,
                                                   uint32_t identity_tag,
                                                   bool *matches);
node_status_t nor_flash_set_downlink_identity(nor_flash_t *flash,
                                              uint32_t identity_tag,
                                              uint32_t last_sequence);
node_status_t nor_flash_restore_downlink_state(nor_flash_t *flash,
                                               uint16_t flags,
                                               uint32_t identity_tag,
                                               uint32_t last_sequence);

#endif
