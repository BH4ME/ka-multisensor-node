#include "bmp585.h"

#include <stddef.h>
#include <string.h>

#include "bmp5_defs.h"

#define BMP585_WRITE_BUFFER_BYTES 33u

static node_status_t bmp5_status_to_node(int8_t result)
{
    return result == BMP5_OK ? NODE_OK : NODE_ERR_IO;
}

static int32_t sign_extend_24(uint32_t value)
{
    if ((value & 0x800000u) != 0u) {
        value |= 0xFF000000u;
    }
    return (int32_t)value;
}

static int32_t temperature_raw_to_centi_c(int32_t raw)
{
    int64_t scaled = (int64_t)raw * 100;
    scaled += scaled >= 0 ? 32768 : -32768;
    return (int32_t)(scaled / 65536);
}

static int32_t pressure_raw_to_pa(uint32_t raw)
{
    return (int32_t)((raw + 32u) / 64u);
}

static BMP5_INTF_RET_TYPE bmp585_i2c_read(uint8_t reg_addr,
                                           uint8_t *read_data,
                                           uint32_t length,
                                           void *intf_ptr)
{
    bmp585_t *sensor = (bmp585_t *)intf_ptr;
    if (sensor == NULL || sensor->hal == NULL || read_data == NULL ||
        sensor->hal->i2c_write_read == NULL) {
        return (BMP5_INTF_RET_TYPE)-1;
    }
    uint8_t tx = reg_addr;
    return sensor->hal->i2c_write_read(sensor->hal->ctx, NODE_I2C_1,
                                       sensor->address, &tx, 1u, read_data,
                                       (size_t)length) == 0
               ? BMP5_INTF_RET_SUCCESS
               : (BMP5_INTF_RET_TYPE)-1;
}

static BMP5_INTF_RET_TYPE bmp585_i2c_write(uint8_t reg_addr,
                                            const uint8_t *write_data,
                                            uint32_t length,
                                            void *intf_ptr)
{
    bmp585_t *sensor = (bmp585_t *)intf_ptr;
    if (sensor == NULL || sensor->hal == NULL || write_data == NULL ||
        sensor->hal->i2c_write == NULL ||
        length + 1u > BMP585_WRITE_BUFFER_BYTES) {
        return (BMP5_INTF_RET_TYPE)-1;
    }

    uint8_t frame[BMP585_WRITE_BUFFER_BYTES] = {0};
    frame[0] = reg_addr;
    memcpy(&frame[1], write_data, (size_t)length);
    return sensor->hal->i2c_write(sensor->hal->ctx, NODE_I2C_1, sensor->address,
                                  frame, (size_t)length + 1u) == 0
               ? BMP5_INTF_RET_SUCCESS
               : (BMP5_INTF_RET_TYPE)-1;
}

static void bmp585_delay_us(uint32_t period_us, void *intf_ptr)
{
    bmp585_t *sensor = (bmp585_t *)intf_ptr;
    if (sensor == NULL || sensor->hal == NULL || sensor->hal->delay_ms == NULL) {
        return;
    }
    uint32_t period_ms = (period_us + 999u) / 1000u;
    sensor->hal->delay_ms(sensor->hal->ctx, period_ms == 0u ? 1u : period_ms);
}

static void configure_bosch_device_struct(bmp585_t *sensor)
{
    memset(&sensor->dev, 0, sizeof(sensor->dev));
    sensor->dev.intf_ptr = sensor;
    sensor->dev.read = bmp585_i2c_read;
    sensor->dev.write = bmp585_i2c_write;
    sensor->dev.delay_us = bmp585_delay_us;
    sensor->dev.intf = BMP5_I2C_INTF;
}

static node_status_t configure_low_power_forced_mode(bmp585_t *sensor)
{
    int8_t result = bmp5_set_power_mode(BMP5_POWERMODE_STANDBY, &sensor->dev);
    if (result != BMP5_OK) {
        return bmp5_status_to_node(result);
    }

    sensor->osr_odr_press.osr_t = BMP5_OVERSAMPLING_1X;
    sensor->osr_odr_press.osr_p = BMP5_OVERSAMPLING_1X;
    sensor->osr_odr_press.press_en = BMP5_ENABLE;
    sensor->osr_odr_press.odr = BMP5_ODR_01_HZ;
    result = bmp5_set_osr_odr_press_config(&sensor->osr_odr_press,
                                           &sensor->dev);
    if (result != BMP5_OK) {
        return bmp5_status_to_node(result);
    }

    struct bmp5_iir_config iir = {0};
    iir.set_iir_t = BMP5_IIR_FILTER_BYPASS;
    iir.set_iir_p = BMP5_IIR_FILTER_BYPASS;
    iir.shdw_set_iir_t = BMP5_DISABLE;
    iir.shdw_set_iir_p = BMP5_DISABLE;
    iir.iir_flush_forced_en = BMP5_ENABLE;
    result = bmp5_set_iir_config(&iir, &sensor->dev);
    if (result != BMP5_OK) {
        return bmp5_status_to_node(result);
    }

    return bmp585_sleep(sensor);
}

static node_status_t init_at_address(bmp585_t *sensor, uint8_t address)
{
    if (sensor->hal->i2c_probe != NULL &&
        sensor->hal->i2c_probe(sensor->hal->ctx, NODE_I2C_1, address) != 0) {
        return NODE_ERR_NOT_FOUND;
    }

    sensor->address = address;
    configure_bosch_device_struct(sensor);
    int8_t result = bmp5_init(&sensor->dev);
    if (result != BMP5_OK) {
        return result == BMP5_E_DEV_NOT_FOUND ? NODE_ERR_NOT_FOUND : NODE_ERR_IO;
    }
    return configure_low_power_forced_mode(sensor);
}

node_status_t bmp585_init(bmp585_t *sensor, node_hal_t *hal)
{
    if (sensor == NULL || hal == NULL || hal->i2c_write == NULL ||
        hal->i2c_write_read == NULL) {
        return NODE_ERR_INVALID;
    }

    memset(sensor, 0, sizeof(*sensor));
    sensor->hal = hal;
    node_status_t status = init_at_address(sensor, BMP585_I2C_ADDRESS_SECONDARY);
    if (status != NODE_OK) {
        status = init_at_address(sensor, BMP585_I2C_ADDRESS_PRIMARY);
    }
    if (status == NODE_OK) {
        sensor->present = true;
        sensor->initialized = true;
    }
    return status;
}

node_status_t bmp585_sleep(bmp585_t *sensor)
{
    if (sensor == NULL || sensor->hal == NULL) {
        return NODE_ERR_INVALID;
    }
    return bmp5_status_to_node(bmp5_set_power_mode(BMP5_POWERMODE_DEEP_STANDBY,
                                                   &sensor->dev));
}

node_status_t bmp585_read(bmp585_t *sensor, bmp585_sample_t *sample)
{
    if (sensor == NULL || sample == NULL || !sensor->initialized) {
        return NODE_ERR_STATE;
    }

    memset(sample, 0, sizeof(*sample));
    int8_t result = bmp5_set_power_mode(BMP5_POWERMODE_FORCED, &sensor->dev);
    if (result != BMP5_OK) {
        return bmp5_status_to_node(result);
    }
    if (sensor->hal->delay_ms != NULL) {
        sensor->hal->delay_ms(sensor->hal->ctx, BMP585_FORCED_READ_SETTLE_MS);
    }

    uint8_t raw[6] = {0};
    result = bmp5_get_regs(BMP5_REG_TEMP_DATA_XLSB, raw, sizeof(raw), &sensor->dev);
    (void)bmp585_sleep(sensor);
    if (result != BMP5_OK) {
        return bmp5_status_to_node(result);
    }

    uint32_t temperature_raw_u32 = ((uint32_t)raw[2] << 16u) |
                                   ((uint32_t)raw[1] << 8u) | raw[0];
    uint32_t pressure_raw = ((uint32_t)raw[5] << 16u) |
                            ((uint32_t)raw[4] << 8u) | raw[3];
    sample->temperature_centi_c = temperature_raw_to_centi_c(
        sign_extend_24(temperature_raw_u32));
    sample->pressure_pa = pressure_raw_to_pa(pressure_raw);
    sample->valid = true;
    return NODE_OK;
}
