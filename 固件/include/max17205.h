#ifndef MAX17205_H
#define MAX17205_H

#include <stdbool.h>
#include <stdint.h>

#include "hal_port.h"
#include "node_types.h"

/* The datasheet shows the 8-bit bus write address as 0x6C. */
#define MAX17205_I2C_ADDRESS 0x36u
/* Internal addresses 0x180..0x1FF use the MAX1720x extended slave. */
#define MAX17205_NVM_I2C_ADDRESS 0x0Bu

#define MAX17205_REG_STATUS 0x00u
#define MAX17205_REG_REP_CAP 0x05u
#define MAX17205_REG_REP_SOC 0x06u
#define MAX17205_REG_TEMP 0x08u
#define MAX17205_REG_VCELL 0x09u
#define MAX17205_REG_CURRENT 0x0Au
#define MAX17205_REG_FULL_CAP_REP 0x35u
#define MAX17205_REG_FSTAT 0x3Du
#define MAX17205_REG_DEVICE_NAME 0x21u
#define MAX17205_REG_PACK_CFG 0xBDu
#define MAX17205_REG_NPACK_CFG 0xB5u
#define MAX17205_REG_BATT 0xDAu
#define MAX17205_REG_NRSENSE 0xCFu

#define MAX17205_PACK_CFG_2S_DIRECT 0x3A02u
#define MAX17205_NRSENSE_10_MOHM 0x03E8u
#define MAX17205_DEVICE_NAME_MODEL_MASK 0x000Fu
#define MAX17205_DEVICE_NAME_MODEL_VALUE 0x0005u
#define MAX17205_FSTAT_DNR_MASK (1u << 0u)

typedef struct {
    uint8_t address;
    uint16_t pack_cfg;
    uint16_t npack_cfg;
    uint16_t nrsense;
    uint16_t device_name;
    /* No pack capacity or LiFePO4 model has been provisioned yet. */
    bool soc_calibrated;
    bool register_map_confirmed;
    bool runtime_configured;
} max17205_t;

typedef struct {
    uint16_t status;
    uint16_t fstat;
    uint16_t pack_cfg;
    uint16_t batt_raw;
    uint16_t current_raw;
    uint16_t repsoc_raw;
    uint16_t repcap_raw;
    uint16_t fullcaprep_raw;
    int32_t battery_mv;
    int32_t battery_ma;
    int32_t soc_permille;
    int32_t rep_cap_mah;
    int32_t full_cap_rep_mah;
    bool data_ready;
    bool soc_provisional;
} max17205_measurement_t;

node_status_t max17205_init(max17205_t *gauge, node_hal_t *hal);
/* Apply only volatile runtime configuration; do not consume NV write cycles. */
node_status_t max17205_configure_2s_direct(max17205_t *gauge,
                                           node_hal_t *hal);
node_status_t max17205_read(max17205_t *gauge,
                            node_hal_t *hal,
                            max17205_measurement_t *measurement);

#endif
