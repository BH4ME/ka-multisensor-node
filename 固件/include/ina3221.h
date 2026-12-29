#ifndef INA3221_H
#define INA3221_H

#include "hal_port.h"

#define INA3221_ADDRESS 0x40u   /* U61 的 A0 接地。HAL 在发报前左移一位。 */
#define INA3221_TIMEOUT_MS 20u
#define INA3221_CHANNELS 3u

typedef struct {
    uint32_t time_ms;
    int32_t bus_mv;
    int32_t shunt_uv;   /* 原始差分电压，保留符号，未扣除零点。 */
    int32_t current_ua;
    int32_t power_uw;   /* 负值表示电流反向。 */
} ina3221_reading_t;

typedef struct {
    bool identified;
    bool asleep;
    bool fresh;         /* 最近一次触发的全部六个寄存器都成功读出。 */
    int16_t zero_uv[INA3221_CHANNELS];
    ina3221_reading_t scan[INA3221_CHANNELS];
    uint32_t errors;
    node_status_t last_status;
} ina3221_t;

/* 首次使用前将结构体清零。开机和每次 STOP 返回后调用。 */
node_status_t ina3221_standby(ina3221_t *meter, const node_hal_t *hal);
node_status_t ina3221_measure(ina3221_t *meter, const node_hal_t *hal);
/* channel 从 0 开始。只应传入外部确认无电流时测得的平均偏置。 */
node_status_t ina3221_set_zero(ina3221_t *meter, unsigned channel, int32_t zero_uv);

#endif
