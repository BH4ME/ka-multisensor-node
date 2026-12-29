#ifndef WS302_MODBUS_H
#define WS302_MODBUS_H

#include <stdbool.h>
#include <stdint.h>

#include "hal_port.h"
#include "node_types.h"

#define WS302_MODBUS_ADDRESS 1u
#define WS302_MODBUS_BAUD 9600u
#define WS302_MODBUS_DATA_BITS 8u
#define WS302_MODBUS_STOP_BITS 1u
#define WS302_MODBUS_REGISTER_COUNT 96u

typedef struct {
    uint8_t address;
    uint16_t register_start;
    uint16_t register_count;
    uint32_t timeout_ms;
} ws302_config_t;

typedef struct {
    uint16_t state1;
    uint16_t state2;
    uint16_t direction_deg;
    float relative_speed_mps;
    float true_direction_deg;
    float true_speed_mps;
    float gust_mps;
    uint16_t registers[WS302_MODBUS_REGISTER_COUNT];
    bool relative_valid;
    bool true_direction_valid;
    bool true_speed_valid;
    bool gust_valid;
} ws302_reading_t;

void ws302_config_set_defaults(ws302_config_t *config);
node_status_t ws302_read(node_hal_t *hal, const ws302_config_t *config, ws302_reading_t *reading);

#endif
