#ifndef RAK3172_LORAWAN_H
#define RAK3172_LORAWAN_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hal_port.h"
#include "rak3172_at.h"

#define RAK3172_LORAWAN_DEFAULT_COMMAND_TIMEOUT_MS 1000u
#define RAK3172_LORAWAN_DEFAULT_JOIN_TIMEOUT_MS 30000u
#define RAK3172_LORAWAN_DEFAULT_RECEIVE_POLL_TIMEOUT_MS 0u
#define RAK3172_LORAWAN_DEFAULT_JOIN_RETRY_INTERVAL_S 8u
#define RAK3172_LORAWAN_DEFAULT_JOIN_RETRY_COUNT 1u
#define RAK3172_LORAWAN_BUSY_RETRY_DELAY_MS 250u
#define RAK3172_LORAWAN_DEFAULT_UPLINK_PORT RAK3172_AT_DEFAULT_PORT
#define RAK3172_LORAWAN_SERVICE_SLICE_MS 25u
#define RAK3172_LORAWAN_DOWNLINK_QUEUE_DEPTH 4u
#define RAK3172_LORAWAN_LINE_BUFFER_BYTES 768u
#define RAK3172_LORAWAN_TRANSFER_BUFFER_BYTES 768u

#define RAK3172_LORAWAN_US915_BAND 5u
#define RAK3172_LORAWAN_US915_CHANNEL_MASK 0x00FFu
#define RAK3172_LORAWAN_CN470_BAND 1u
#define RAK3172_LORAWAN_CN470_CHANNEL_MASK 0x0001u

typedef struct {
    bool enabled;
    uint8_t band;
    uint16_t channel_mask;
} rak3172_radio_profile_t;

typedef struct {
    node_uart_id_t uart_port;
    node_uart_config_t uart;
    uint8_t uplink_port;
    uint32_t command_timeout_ms;
    uint32_t join_timeout_ms;
    uint32_t receive_poll_timeout_ms;
    uint32_t join_retry_interval_s;
    uint32_t join_retry_count;
    rak3172_radio_profile_t radio_profile;
} rak3172_lorawan_config_t;

typedef void (*rak3172_lorawan_service_fn)(void *context);

typedef struct {
    node_hal_t transport_hal;
    rak3172_lorawan_config_t config;

    uint8_t line_buffer[RAK3172_LORAWAN_LINE_BUFFER_BYTES];
    size_t line_length;

    rak3172_downlink_t downlink_queue[RAK3172_LORAWAN_DOWNLINK_QUEUE_DEPTH];
    size_t downlink_head;
    size_t downlink_tail;
    size_t downlink_count;
    bool downlink_overflow;

    rak3172_event_t transaction_event;
    bool transaction_ok;
    bool transaction_error;
    bool transaction_busy_error;
    bool transaction_join_status_valid;
    bool transaction_joined;
    bool transaction_rssi_valid;
    int32_t transaction_rssi_dbm;
    bool transaction_radio_band_valid;
    uint8_t transaction_radio_band;
    bool transaction_radio_mask_valid;
    uint16_t transaction_radio_mask;
    bool capture_join_status;
    bool capture_rssi;
    bool capture_radio_band;
    bool capture_radio_mask;

    bool initialized;
    bool joined;
    bool confirmed_mode_valid;
    bool confirmed_mode;
    bool transaction_active;
    rak3172_lorawan_service_fn service_fn;
    void *service_context;
} rak3172_lorawan_t;

void rak3172_lorawan_config_set_defaults(rak3172_lorawan_config_t *config);

void rak3172_lorawan_config_set_us915(rak3172_lorawan_config_t *config);

void rak3172_lorawan_config_set_cn470(rak3172_lorawan_config_t *config);

/*
 * Configure the RAK3172 UART and reset the adapter state. The adapter uses
 * hal->uart_transfer for both command transactions and asynchronous polling.
 */
node_status_t rak3172_lorawan_init(rak3172_lorawan_t *adapter,
                                   node_hal_t *hal,
                                   const rak3172_lorawan_config_t *config);

/*
 * Initialize the adapter from the board UART callbacks and install its
 * LoRaWAN shims into hal. The general hal.ctx remains untouched; only the
 * optional hal->lorawan_ctx is set to adapter.
 */
node_status_t rak3172_lorawan_attach_hal(
    node_hal_t *hal,
    rak3172_lorawan_t *adapter,
    const rak3172_lorawan_config_t *config);

/* Write and read back BAND and MASK when the configured profile is enabled. */
node_status_t rak3172_lorawan_configure_radio(rak3172_lorawan_t *adapter);

/*
 * Install a short cooperative-service hook used while a synchronous AT
 * transaction is split into UART-sized time slices. The hook must be quick,
 * non-blocking, and must not start another RAK3172 transaction.
 */
void rak3172_lorawan_set_service_hook(
    rak3172_lorawan_t *adapter,
    rak3172_lorawan_service_fn service_fn,
    void *service_context);

node_status_t rak3172_lorawan_join(rak3172_lorawan_t *adapter,
                                   uint32_t timeout_ms);

node_status_t rak3172_lorawan_send(rak3172_lorawan_t *adapter,
                                   const uint8_t *data,
                                   size_t length,
                                   bool confirmed,
                                   uint32_t ack_timeout_ms);

node_status_t rak3172_lorawan_send_port(rak3172_lorawan_t *adapter,
                                        uint8_t port,
                                        const uint8_t *data,
                                        size_t length,
                                        bool confirmed,
                                        uint32_t ack_timeout_ms);

node_status_t rak3172_lorawan_receive(rak3172_lorawan_t *adapter,
                                      uint8_t *data,
                                      size_t capacity,
                                      size_t *length);

node_status_t rak3172_lorawan_receive_downlink(
    rak3172_lorawan_t *adapter,
    rak3172_downlink_t *downlink);

node_status_t rak3172_lorawan_get_rssi(rak3172_lorawan_t *adapter,
                                       int32_t *rssi_dbm);

bool rak3172_lorawan_is_joined(const rak3172_lorawan_t *adapter);

/*
 * Optional callback shims. The callback context must be a
 * rak3172_lorawan_t instance.
 */
int rak3172_lorawan_hal_join(void *context, uint32_t timeout_ms);
int rak3172_lorawan_hal_send(void *context,
                             const uint8_t *data,
                             size_t length,
                             bool confirmed,
                             uint32_t ack_timeout_ms);
int rak3172_lorawan_hal_send_port(void *context,
                                  uint8_t port,
                                  const uint8_t *data,
                                  size_t length,
                                  bool confirmed,
                                  uint32_t ack_timeout_ms);
int rak3172_lorawan_hal_receive(void *context,
                                uint8_t *data,
                                size_t capacity,
                                size_t *length);
int rak3172_lorawan_hal_get_rssi(void *context, int32_t *rssi_dbm);

#endif
