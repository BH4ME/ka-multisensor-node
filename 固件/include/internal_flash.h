#ifndef INTERNAL_FLASH_H
#define INTERNAL_FLASH_H

#include <stdbool.h>
#include <stdint.h>

#include "hal_port.h"
#include "node_types.h"

#define INTERNAL_FLASH_RECORD_MAGIC 0x494E544Cu
#define INTERNAL_FLASH_RECORD_BYTES 192u

typedef struct {
    uint32_t magic;
    uint16_t type;
    uint16_t length;
    uint32_t sequence;
    uint32_t timestamp_or_sequence;
    uint16_t crc;
    uint16_t reserved;
} internal_flash_record_header_t;

#define INTERNAL_FLASH_RECORD_PAYLOAD_BYTES \
    (INTERNAL_FLASH_RECORD_BYTES - sizeof(internal_flash_record_header_t))

typedef struct {
    node_hal_t *hal;
    uint32_t base_address;
    uint32_t page_size;
    uint32_t capacity;
    uint32_t record_capacity;
    uint32_t next_address;
    uint32_t flush_address;
    uint32_t next_sequence;
    bool append_blocked;
    bool clear_pending;
    bool ready;
} internal_flash_log_t;

node_status_t internal_flash_log_init(internal_flash_log_t *log,
                                      node_hal_t *hal,
                                      uint32_t base_address,
                                      uint32_t page_size,
                                      uint32_t capacity);
node_status_t internal_flash_log_append(internal_flash_log_t *log,
                                        uint16_t type,
                                        uint32_t timestamp_or_sequence,
                                        const uint8_t *data,
                                        uint16_t length);
bool internal_flash_log_full(const internal_flash_log_t *log);
node_status_t internal_flash_log_read(const internal_flash_log_t *log,
                                      uint32_t address,
                                      internal_flash_record_header_t *header,
                                      uint8_t *payload,
                                      size_t payload_capacity);
node_status_t internal_flash_log_clear(internal_flash_log_t *log);

struct nor_flash;
node_status_t internal_flash_log_flush_to_nor(internal_flash_log_t *log,
                                               struct nor_flash *nor);

#endif
