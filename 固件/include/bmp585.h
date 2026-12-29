/* BMP585 pressure/temperature adapter for the always-on I2C1 domain. */
#ifndef BMP585_H
#define BMP585_H

#include <stdbool.h>
#include <stdint.h>

#include "bmp5.h"
#include "hal_port.h"
#include "node_types.h"

#define BMP585_I2C_ADDRESS_PRIMARY BMP5_I2C_ADDR_PRIM
#define BMP585_I2C_ADDRESS_SECONDARY BMP5_I2C_ADDR_SEC
#define BMP585_FORCED_READ_SETTLE_MS 10u

typedef struct {
    int32_t temperature_centi_c;
    int32_t pressure_pa;
    bool valid;
} bmp585_sample_t;

typedef struct {
    node_hal_t *hal;
    struct bmp5_dev dev;
    struct bmp5_osr_odr_press_config osr_odr_press;
    uint8_t address;
    bool present;
    bool initialized;
} bmp585_t;

node_status_t bmp585_init(bmp585_t *sensor, node_hal_t *hal);
node_status_t bmp585_read(bmp585_t *sensor, bmp585_sample_t *sample);
node_status_t bmp585_sleep(bmp585_t *sensor);

#endif
