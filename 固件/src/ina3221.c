#include "ina3221.h"

/* 三路全开，各一次转换，分流和总线各 1.1 ms。低三位选择工作模式。 */
#define CONFIG_OFF  0x7120u
#define CONFIG_ONCE 0x7123u
#define REG_CONFIG  0x00u
#define REG_MASK    0x0fu
#define READY_BIT   0x0001u

static const int32_t shunt_mohm[] = {100, 20, 220};  /* R243、R244、R245 */

static node_status_t read_word(const node_hal_t *hal, uint8_t reg, uint16_t *word)
{
    uint8_t data[2];
    if (hal->i2c_write_read(hal->ctx, NODE_I2C_1, INA3221_ADDRESS,
                            &reg, 1u, data, 2u) != 0) {
        return NODE_ERR_IO;
    }
    *word = ((uint16_t)data[0] << 8) | data[1];
    return NODE_OK;
}

static node_status_t configure(const node_hal_t *hal, uint16_t config)
{
    uint8_t data[] = {REG_CONFIG, (uint8_t)(config >> 8), (uint8_t)config};
    return hal->i2c_write(hal->ctx, NODE_I2C_1, INA3221_ADDRESS,
                          data, sizeof(data)) == 0 ? NODE_OK : NODE_ERR_IO;
}

static node_status_t identify(const node_hal_t *hal)
{
    uint16_t manufacturer, die;
    if (read_word(hal, 0xfeu, &manufacturer) != NODE_OK ||
        read_word(hal, 0xffu, &die) != NODE_OK) {
        return NODE_ERR_IO;
    }
    return manufacturer == 0x5449u && die == 0x3220u ? NODE_OK : NODE_ERR_NOT_FOUND;
}

static node_status_t stop_and_check(const node_hal_t *hal)
{
    uint16_t config;
    if (configure(hal, CONFIG_OFF) != NODE_OK ||
        read_word(hal, REG_CONFIG, &config) != NODE_OK || config != CONFIG_OFF) {
        return NODE_ERR_IO;
    }
    return NODE_OK;
}

static node_status_t record(ina3221_t *meter, node_status_t status)
{
    meter->last_status = status;
    if (status != NODE_OK) {
        meter->fresh = false;
        ++meter->errors;
    }
    return status;
}

node_status_t ina3221_standby(ina3221_t *meter, const node_hal_t *hal)
{
    if (meter == NULL || hal == NULL) {
        return NODE_ERR_INVALID;
    }
    meter->identified = false;
    meter->asleep = false;
    meter->fresh = false;
    if (!hal->i2c_write || !hal->i2c_write_read || !hal->millis || !hal->delay_ms) {
        return record(meter, NODE_ERR_NOT_CONFIGURED);
    }
    /* 先认芯片再发配置，避免旧板上同地址的其他器件被误写。 */
    node_status_t status = identify(hal);
    if (status == NODE_OK) {
        meter->identified = true;
        status = stop_and_check(hal);
        meter->asleep = status == NODE_OK;
    }
    return record(meter, status);
}

static node_status_t wait_ready(const node_hal_t *hal)
{
    /* 写入 0x7123 会清除旧的 CVRF。读标志也会清零，读到 1 就返回。 */
    uint32_t start = hal->millis(hal->ctx);
    for (unsigned i = 0; i < INA3221_TIMEOUT_MS; ++i) {
        uint16_t flags;
        if (hal->millis(hal->ctx) - start >= INA3221_TIMEOUT_MS) {
            break;
        }
        if (read_word(hal, REG_MASK, &flags) != NODE_OK) {
            return NODE_ERR_IO;
        }
        if (hal->millis(hal->ctx) - start > INA3221_TIMEOUT_MS) {
            break;
        }
        if (flags & READY_BIT) {
            return NODE_OK;
        }
        hal->delay_ms(hal->ctx, 1u);
    }
    return NODE_ERR_TIMEOUT;
}

/* 两种电压寄存器都是 13 位补码，低三位保留。 */
static int32_t code13(uint16_t word)
{
    int32_t code = word >> 3;
    return code >= 4096 ? code - 8192 : code;
}

static node_status_t read_channels(ina3221_t *meter, const node_hal_t *hal)
{
    ina3221_reading_t values[INA3221_CHANNELS];
    uint32_t time = hal->millis(hal->ctx);
    for (unsigned i = 0; i < INA3221_CHANNELS; ++i) {
        uint16_t shunt, bus;
        if (read_word(hal, 1u + 2u*i, &shunt) != NODE_OK ||
            read_word(hal, 2u + 2u*i, &bus) != NODE_OK) {
            return NODE_ERR_IO;
        }
        ina3221_reading_t *v = &values[i];
        v->time_ms = time;
        v->bus_mv = code13(bus) * 8;
        v->shunt_uv = code13(shunt) * 40;
        v->current_ua = (v->shunt_uv - meter->zero_uv[i]) * 1000 / shunt_mohm[i];
        v->power_uw = (int32_t)((int64_t)v->bus_mv * v->current_ua / 1000);
    }
    /* 任一通道读失败时，不允许前几个新数值混入旧快照。 */
    for (unsigned i = 0; i < INA3221_CHANNELS; ++i) {
        meter->scan[i] = values[i];
    }
    return NODE_OK;
}

node_status_t ina3221_measure(ina3221_t *meter, const node_hal_t *hal)
{
    if (!meter || !hal) {
        return NODE_ERR_INVALID;
    }
    meter->fresh = false;
    if (!meter->identified || !meter->asleep || !hal->i2c_write ||
        !hal->i2c_write_read || !hal->millis || !hal->delay_ms) {
        return record(meter, NODE_ERR_NOT_CONFIGURED);
    }
    meter->asleep = false;
    node_status_t status = configure(hal, CONFIG_ONCE);
    if (status == NODE_OK) {
        status = wait_ready(hal);
    }
    if (status == NODE_OK) {
        status = read_channels(meter, hal);
    }
    /* 即使触发写失败也尝试停机。单次模式本身在转换后自动停机。 */
    meter->asleep = stop_and_check(hal) == NODE_OK;
    if (!meter->asleep && status == NODE_OK) {
        status = NODE_ERR_IO;
    }
    meter->fresh = status == NODE_OK;
    return record(meter, status);
}

node_status_t ina3221_set_zero(ina3221_t *meter, unsigned channel, int32_t zero_uv)
{
    /* 2 mV 为防止单位录错的软件边界。校零值只保存在 RAM。 */
    if (!meter || channel >= INA3221_CHANNELS || zero_uv < -2000 || zero_uv > 2000) {
        return NODE_ERR_INVALID;
    }
    meter->zero_uv[channel] = (int16_t)zero_uv;
    meter->fresh = false;
    return NODE_OK;
}
