/* Optional SHT40 humidity adapter on the always-on I2C1 bus. */
#ifndef SHT40_H
#define SHT40_H

#include <stdbool.h>
#include <stdint.h>

#include "hal_port.h"
#include "node_types.h"

#define SHT40_I2C_ADDRESS 0x44u
#define SHT40_MEASURE_HIGH_PRECISION 0xFDu
#define SHT40_MEASURE_DELAY_MS 10u

typedef struct {
    int32_t temperature_centi_c;
    int32_t humidity_centi_pct;
    bool valid;
} sht40_sample_t;

typedef struct {
    node_hal_t *hal;
    uint8_t address;
    bool present;
    bool initialized;
} sht40_t;

node_status_t sht40_init(sht40_t *sensor, node_hal_t *hal);
node_status_t sht40_read(sht40_t *sensor, sht40_sample_t *sample);

#endif
