#ifndef MX25R6435_H
#define MX25R6435_H

#include <stdbool.h>
#include <stdint.h>

#include "hal_port.h"
#include "node_types.h"

#define MX25R6435_JEDEC_ID_BYTES 3u
#define MX25R6435_TOTAL_BYTES (8u * 1024u * 1024u)
#define MX25R6435_PAGE_BYTES 256u
#define MX25R6435_SECTOR_BYTES 4096u
#define MX25R6435_DEFAULT_READY_TIMEOUT_MS 5000u
#define MX25R6435_POLL_INTERVAL_MS 1u

typedef enum {
    MX25R6435_STATE_UNINITIALIZED = 0,
    MX25R6435_STATE_DEEP_POWER_DOWN,
    MX25R6435_STATE_READY,
    MX25R6435_STATE_BUSY,
    MX25R6435_STATE_ERROR
} mx25r6435_state_t;

typedef enum {
    MX25R6435_EVENT_WAKE = 0,
    MX25R6435_EVENT_STATUS_READ,
    MX25R6435_EVENT_WAIT_READY,
    MX25R6435_EVENT_PROBE,
    MX25R6435_EVENT_READ,
    MX25R6435_EVENT_PROGRAM,
    MX25R6435_EVENT_ERASE_SECTOR,
    MX25R6435_EVENT_POWER_DOWN
} mx25r6435_event_t;

typedef void (*mx25r6435_event_callback_t)(void *context,
                                           mx25r6435_event_t event,
                                           node_status_t status,
                                           uint8_t status_register);

typedef struct {
    node_hal_t *hal;
    uint8_t jedec_id[MX25R6435_JEDEC_ID_BYTES];
    uint8_t status_register;
    node_status_t last_status;
    mx25r6435_state_t state;
    mx25r6435_event_callback_t event_callback;
    void *event_context;
    bool present;
} mx25r6435_t;

node_status_t mx25r6435_init(mx25r6435_t *flash, node_hal_t *hal);
node_status_t mx25r6435_set_event_callback(mx25r6435_t *flash,
                                            mx25r6435_event_callback_t callback,
                                            void *context);
node_status_t mx25r6435_probe(mx25r6435_t *flash);
node_status_t mx25r6435_read(mx25r6435_t *flash,
                             uint32_t address,
                             uint8_t *data,
                             size_t length);
node_status_t mx25r6435_program(mx25r6435_t *flash,
                                uint32_t address,
                                const uint8_t *data,
                                size_t length);
node_status_t mx25r6435_erase_sector(mx25r6435_t *flash,
                                     uint32_t address);
node_status_t mx25r6435_power_down(mx25r6435_t *flash);
mx25r6435_state_t mx25r6435_get_state(const mx25r6435_t *flash);
bool mx25r6435_is_busy(const mx25r6435_t *flash);

#endif
