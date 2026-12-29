#ifndef SDP33_H
#define SDP33_H

#include <stdbool.h>
#include <stdint.h>

#include "hal_port.h"
#include "node_types.h"

#define SDP33_I2C_ADDRESS 0x21u
#define SDP33_POWER_ON_SETTLE_MS 100u

typedef struct {
    float differential_pressure_pa;
    float temperature_c;
    bool valid;
} sdp33_measurement_t;

typedef struct {
    node_hal_t *hal;
    uint8_t address;
    bool measuring;
} sdp33_t;

node_status_t sdp33_init(sdp33_t *sensor, node_hal_t *hal);
node_status_t sdp33_probe(node_hal_t *hal);
node_status_t sdp33_start(sdp33_t *sensor);
node_status_t sdp33_stop(sdp33_t *sensor);
node_status_t sdp33_read(sdp33_t *sensor, sdp33_measurement_t *measurement);

#endif
