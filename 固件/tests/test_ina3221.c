#include <assert.h>
#include <stdint.h>
#include "mock_ina3221.h"

static uint32_t ms;
static unsigned polls;
static bool frozen;
static int fail_reg = -1;
static bool wrong_id;
static bool stuck;
static bool fail_stop;

static uint32_t clock_ms(void *ctx)
{
    (void)ctx;
    return ms;
}

static void delay_ms(void *ctx, uint32_t delay)
{
    (void)ctx;
    if (!frozen) {
        ms += delay;
    }
}

static int read_register(void *ctx, node_i2c_id_t bus, uint8_t address,
                         const uint8_t *tx, size_t n, uint8_t *rx, size_t length)
{
    int result = mock_ina_read(ctx, bus, address, tx, n, rx, length);
    if (result != 0 || *tx == fail_reg) {
        return -1;
    }
    if (*tx == 0xff && wrong_id) {
        rx[0] = 0;
    }
    if (*tx == 0 && fail_stop) {
        rx[1] = 0x27;
    }
    if (*tx == 0x0f) {
        ++polls;
        if (stuck || polls < 8) {
            rx[1] = 0;
        }
    }
    return 0;
}

int main(void)
{
    ina3221_t meter = {0};
    node_hal_t hal = {.i2c_write = mock_ina_write, .i2c_write_read = read_register,
                      .millis = clock_ms, .delay_ms = delay_ms};
    wrong_id = true;
    mock_config = 0x7127;
    assert(ina3221_standby(&meter, &hal) == NODE_ERR_NOT_FOUND);
    assert(!meter.identified && mock_config == 0x7127);
    wrong_id = false;
    assert(ina3221_standby(&meter, &hal) == NODE_OK);
    assert(meter.identified && meter.asleep && mock_config == 0x7120);
    ms = UINT32_MAX - 3;
    assert(ina3221_measure(&meter, &hal) == NODE_OK);
    assert(meter.fresh && meter.asleep && ms == 3 && mock_starts == 1);
    assert(meter.scan[0].shunt_uv == -80000);
    assert(meter.scan[0].current_ua == -800000);
    assert(meter.scan[0].power_uw == -4000000);
    assert(meter.scan[1].current_ua == 100000);
    assert(meter.scan[1].power_uw == 500000);
    assert(meter.scan[2].current_ua == 10000);
    assert(meter.scan[2].power_uw == 32960);
    assert(ina3221_set_zero(&meter, 1, 40) == NODE_OK);
    assert(!meter.fresh);
    assert(ina3221_set_zero(&meter, 3, 40) == NODE_ERR_INVALID);
    assert(ina3221_set_zero(&meter, 0, 2001) == NODE_ERR_INVALID);
    assert(ina3221_measure(&meter, &hal) == NODE_OK);
    assert(meter.scan[1].current_ua == 98000);

    mock_tp5_mv = 4600;
    fail_reg = 6;
    assert(ina3221_measure(&meter, &hal) == NODE_ERR_IO);
    assert(!meter.fresh && meter.scan[1].bus_mv == 5000 && meter.asleep);
    fail_reg = -1;
    stuck = true;
    for (unsigned trial = 0; trial < 2; ++trial) {
        polls = 0;
        frozen = trial != 0;
        assert(ina3221_measure(&meter, &hal) == NODE_ERR_TIMEOUT);
        assert(polls == INA3221_TIMEOUT_MS && meter.asleep && !meter.fresh);
    }
    stuck = false;
    fail_stop = true;
    assert(ina3221_measure(&meter, &hal) == NODE_ERR_IO);
    assert(!meter.asleep && !meter.fresh);
    assert(ina3221_measure(&meter, &hal) == NODE_ERR_NOT_CONFIGURED);
    fail_stop = false;
    assert(ina3221_standby(&meter, &hal) == NODE_OK);
    assert(meter.zero_uv[1] == 40 && meter.errors == 6);
    return 0;
}
