#include "max17205.h"

static node_status_t read_word(node_hal_t *hal,
                               uint8_t address,
                               uint8_t reg,
                               uint16_t *value)
{
    uint8_t rx[2] = {0u, 0u};
    if (hal == NULL || value == NULL || hal->i2c_write_read == NULL) {
        return NODE_ERR_INVALID;
    }
    if (hal->i2c_write_read(hal->ctx, NODE_I2C_1, address, &reg, 1u, rx,
                            sizeof(rx)) != 0) {
        return NODE_ERR_IO;
    }
    /* MAX1720x I2C words are transmitted least-significant byte first. */
    *value = (uint16_t)rx[0] | (uint16_t)((uint16_t)rx[1] << 8u);
    return NODE_OK;
}

static node_status_t write_word(node_hal_t *hal,
                                uint8_t address,
                                uint8_t reg,
                                uint16_t value)
{
    uint8_t tx[3] = {
        reg,
        (uint8_t)value,
        (uint8_t)(value >> 8u)
    };
    if (hal == NULL || hal->i2c_write == NULL) {
        return NODE_ERR_INVALID;
    }
    return hal->i2c_write(hal->ctx, NODE_I2C_1, address, tx, sizeof(tx)) == 0
               ? NODE_OK
               : NODE_ERR_IO;
}

static node_status_t write_word_and_verify(node_hal_t *hal,
                                           uint8_t address,
                                           uint8_t reg,
                                           uint16_t value)
{
    node_status_t status = write_word(hal, address, reg, value);
    if (status != NODE_OK) {
        return status;
    }
    uint16_t readback = 0u;
    status = read_word(hal, address, reg, &readback);
    return status != NODE_OK
               ? status
               : (readback == value ? NODE_OK : NODE_ERR_STATE);
}

static int32_t current_raw_to_ma(uint16_t raw)
{
    /* 1.5625 uV / 10 mOhm = 0.15625 mA = 5/32 mA per LSB. */
    return ((int32_t)(int16_t)raw * 5) / 32;
}

static int32_t soc_raw_to_permille(uint16_t raw)
{
    int32_t permille = ((int32_t)raw * 10 + 128) / 256;
    if (permille < 0) {
        return 0;
    }
    if (permille > 1000) {
        return 1000;
    }
    return permille;
}

static int32_t capacity_raw_to_mah(uint16_t raw)
{
    /* 5 uVh / 10 mOhm = 0.5 mAh per LSB. */
    return ((int32_t)raw + 1) / 2;
}

node_status_t max17205_init(max17205_t *gauge, node_hal_t *hal)
{
    if (gauge == NULL || hal == NULL || hal->i2c_write_read == NULL) {
        return NODE_ERR_INVALID;
    }

    gauge->address = MAX17205_I2C_ADDRESS;
    gauge->pack_cfg = 0u;
    gauge->npack_cfg = 0u;
    gauge->nrsense = 0u;
    gauge->device_name = 0u;
    gauge->soc_calibrated = false;
    gauge->register_map_confirmed = false;
    gauge->runtime_configured = false;

    /* DevName (0x21) is one ordinary 16-bit register, not a string. */
    node_status_t status = read_word(hal, gauge->address,
                                     MAX17205_REG_DEVICE_NAME,
                                     &gauge->device_name);
    if (status != NODE_OK) {
        return status;
    }
    if ((gauge->device_name & MAX17205_DEVICE_NAME_MODEL_MASK) !=
        MAX17205_DEVICE_NAME_MODEL_VALUE) {
        return NODE_ERR_STATE;
    }

    status = read_word(hal, gauge->address, MAX17205_REG_PACK_CFG,
                       &gauge->pack_cfg);
    if (status != NODE_OK) {
        return status;
    }
    /*
     * The MAX17205 exposes the extended nonvolatile map through its
     * secondary 7-bit I2C address (0x0B).  The register byte remains the
     * low byte of the internal address, so do not use the normal 0x36 map
     * for these reads.
     */
    status = read_word(hal, MAX17205_NVM_I2C_ADDRESS,
                       MAX17205_REG_NPACK_CFG,
                       &gauge->npack_cfg);
    if (status != NODE_OK) {
        return status;
    }
    status = read_word(hal, MAX17205_NVM_I2C_ADDRESS,
                       MAX17205_REG_NRSENSE,
                       &gauge->nrsense);
    if (status != NODE_OK) {
        return status;
    }
    gauge->register_map_confirmed = true;
    return NODE_OK;
}

node_status_t max17205_configure_2s_direct(max17205_t *gauge,
                                           node_hal_t *hal)
{
    if (gauge == NULL || hal == NULL || !gauge->register_map_confirmed) {
        return NODE_ERR_NOT_CONFIGURED;
    }
    /*
     * nPackCfg is nonvolatile shadow memory with a finite write budget. The
     * runtime PackCfg write is enough for this boot and avoids consuming that
     * budget. A later production provisioning step may persist it explicitly.
     */
    if (gauge->nrsense != MAX17205_NRSENSE_10_MOHM) {
        return NODE_ERR_STATE;
    }
    node_status_t status = write_word_and_verify(
        hal, gauge->address, MAX17205_REG_PACK_CFG,
        MAX17205_PACK_CFG_2S_DIRECT);
    if (status == NODE_OK) {
        gauge->pack_cfg = MAX17205_PACK_CFG_2S_DIRECT;
        gauge->runtime_configured = true;
    }
    return status;
}

node_status_t max17205_read(max17205_t *gauge,
                            node_hal_t *hal,
                            max17205_measurement_t *measurement)
{
    if (gauge == NULL || hal == NULL || measurement == NULL ||
        !gauge->runtime_configured) {
        return NODE_ERR_NOT_CONFIGURED;
    }

    *measurement = (max17205_measurement_t){0};
    node_status_t status = read_word(hal, gauge->address,
                                     MAX17205_REG_STATUS,
                                     &measurement->status);
    if (status != NODE_OK) {
        return status;
    }
    status = read_word(hal, gauge->address, MAX17205_REG_FSTAT,
                       &measurement->fstat);
    if (status != NODE_OK) {
        return status;
    }
    status = read_word(hal, gauge->address, MAX17205_REG_PACK_CFG,
                       &measurement->pack_cfg);
    if (status != NODE_OK) {
        return status;
    }
    status = read_word(hal, gauge->address, MAX17205_REG_BATT,
                       &measurement->batt_raw);
    if (status != NODE_OK) {
        return status;
    }
    status = read_word(hal, gauge->address, MAX17205_REG_CURRENT,
                       &measurement->current_raw);
    if (status != NODE_OK) {
        return status;
    }
    status = read_word(hal, gauge->address, MAX17205_REG_REP_SOC,
                       &measurement->repsoc_raw);
    if (status != NODE_OK) {
        return status;
    }
    status = read_word(hal, gauge->address, MAX17205_REG_REP_CAP,
                       &measurement->repcap_raw);
    if (status != NODE_OK) {
        return status;
    }
    status = read_word(hal, gauge->address, MAX17205_REG_FULL_CAP_REP,
                       &measurement->fullcaprep_raw);
    if (status != NODE_OK) {
        return status;
    }

    measurement->battery_mv = ((int32_t)measurement->batt_raw * 5) / 4;
    measurement->battery_ma = current_raw_to_ma(measurement->current_raw);
    measurement->soc_permille = soc_raw_to_permille(measurement->repsoc_raw);
    measurement->rep_cap_mah = capacity_raw_to_mah(measurement->repcap_raw);
    measurement->full_cap_rep_mah =
        capacity_raw_to_mah(measurement->fullcaprep_raw);
    measurement->data_ready =
        (measurement->fstat & MAX17205_FSTAT_DNR_MASK) == 0u;
    measurement->soc_provisional = !gauge->soc_calibrated;
    return NODE_OK;
}
