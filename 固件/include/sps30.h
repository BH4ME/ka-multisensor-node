#ifndef SPS30_H
#define SPS30_H

#include <stdbool.h>
#include <stdint.h>

#include "hal_port.h"
#include "node_types.h"

#define SPS30_I2C_ADDRESS 0x69u
#define SPS30_POWER_ON_SETTLE_MS 100u

typedef struct {
    float pm1_0_ug_m3;
    float pm2_5_ug_m3;
    float pm4_0_ug_m3;
    float pm10_ug_m3;
    bool valid;
} sps30_measurement_t;

typedef struct {
    node_hal_t *hal;
    uint8_t address;
    bool measuring;
} sps30_t;

node_status_t sps30_init(sps30_t *sensor, node_hal_t *hal);
node_status_t sps30_probe(node_hal_t *hal);
node_status_t sps30_start(sps30_t *sensor);
node_status_t sps30_stop(sps30_t *sensor);
node_status_t sps30_sleep(sps30_t *sensor);
node_status_t sps30_read(sps30_t *sensor, sps30_measurement_t *measurement);

#endif
