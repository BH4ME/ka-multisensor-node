#include "power_manager.h"

#include <string.h>

typedef struct {
    node_signal_t power_enable;
    node_signal_t power_good;
} domain_control_t;

static bool valid_domain(node_power_domain_t domain)
{
    return (unsigned)domain < NODE_DOMAIN_COUNT;
}

static bool domain_is_active(const power_manager_t *manager,
                             node_power_domain_t domain)
{
    return manager != NULL && valid_domain(domain) &&
           (manager->enabled[domain] ||
            manager->state_unknown[domain] ||
            manager->reserved[domain] ||
            manager->rail_asserted[domain]);
}

static bool has_other_active_domain(const power_manager_t *manager,
                                    node_power_domain_t target)
{
    if (manager == NULL || !valid_domain(target)) {
        return false;
    }

    for (node_power_domain_t domain = NODE_DOMAIN_SENSOR_1;
         domain < NODE_DOMAIN_COUNT;
         ++domain) {
        if (domain != target && domain_is_active(manager, domain)) {
            return true;
        }
    }
    return false;
}

static void invalidate_claim(power_manager_t *manager,
                             node_power_domain_t domain)
{
    if (manager == NULL || !valid_domain(domain)) {
        return;
    }

    power_manager_claim_t *claim = manager->claim_owner[domain];
    if (claim != NULL) {
        claim->manager = NULL;
        claim->phase = POWER_MANAGER_CLAIM_INVALID;
        claim->active = false;
        claim->inhibit_asserted = false;
        claim->selector_a_valid = false;
        claim->selector_b_valid = false;
        claim->power_good_confirmed = false;
        claim->bus_released = false;
    }
    manager->claim_owner[domain] = NULL;
}

static bool claim_is_valid(const power_manager_t *manager,
                           const power_manager_claim_t *claim,
                           node_power_domain_t domain)
{
    return manager != NULL && claim != NULL && valid_domain(domain) &&
           claim->manager == manager && claim->domain == domain &&
           claim->active && manager->claim_owner[domain] == claim &&
           manager->claim_generation[domain] == claim->generation &&
           ((claim->phase == POWER_MANAGER_CLAIM_RESERVED &&
             manager->reserved[domain]) ||
            (claim->phase == POWER_MANAGER_CLAIM_RAIL_ASSERTED &&
             manager->reserved[domain]) ||
            (claim->phase == POWER_MANAGER_CLAIM_ENABLED &&
             manager->enabled[domain]));
}

static uint32_t next_claim_generation(power_manager_t *manager,
                                      node_power_domain_t domain)
{
    ++manager->claim_generation[domain];
    if (manager->claim_generation[domain] == 0u) {
        ++manager->claim_generation[domain];
    }
    return manager->claim_generation[domain];
}

static bool is_sensor_2_selector_signal(node_signal_t signal)
{
    return signal == NODE_SIGNAL_SENSOR_2_EN ||
           signal == NODE_SIGNAL_SPST_4_INH ||
           signal == NODE_SIGNAL_SPST_A ||
           signal == NODE_SIGNAL_SPST_B;
}

static bool get_domain_control(node_power_domain_t domain,
                               domain_control_t *control)
{
    if (control == NULL) {
        return false;
    }

    switch (domain) {
    case NODE_DOMAIN_SENSOR_1:
        control->power_enable = NODE_SIGNAL_SENSOR_1_EN;
        control->power_good = NODE_SIGNAL_SENSOR_1_PG;
        return true;
    case NODE_DOMAIN_SENSOR_2:
        control->power_enable = NODE_SIGNAL_SENSOR_2_EN;
        control->power_good = NODE_SIGNAL_SENSOR_2_PG;
        return true;
    case NODE_DOMAIN_SENSOR_3:
        control->power_enable = NODE_SIGNAL_SENSOR_3_EN;
        control->power_good = NODE_SIGNAL_SENSOR_3_PG;
        return true;
    default:
        return false;
    }
}

static bool write_signal(power_manager_t *manager,
                         node_signal_t signal,
                         bool level)
{
    if (manager == NULL || manager->hal == NULL ||
        manager->hal->gpio_write == NULL) {
        return false;
    }
    return manager->hal->gpio_write(manager->hal->ctx, signal, level);
}

static bool prepare_power_down(power_manager_t *manager,
                               node_power_domain_t domain)
{
    if (manager == NULL || manager->hal == NULL ||
        manager->hal->prepare_power_down == NULL) {
        return false;
    }
    return manager->hal->prepare_power_down(manager->hal->ctx, domain);
}

static bool isolate_domain(power_manager_t *manager,
                           node_power_domain_t domain)
{
    switch (domain) {
    case NODE_DOMAIN_SENSOR_1:
        if (!write_signal(manager, NODE_SIGNAL_RS485_DE, false)) {
            return false;
        }
        return write_signal(manager, NODE_SIGNAL_RS485_RE, false);
    case NODE_DOMAIN_SENSOR_2:
        if (!write_signal(manager, NODE_SIGNAL_SENSOR_2_BUS_ISO, true)) {
            return false;
        }
        if (!write_signal(manager, NODE_SIGNAL_SPST_4_INH, true)) {
            return false;
        }
        if (!write_signal(manager, NODE_SIGNAL_SPST_A, false)) {
            return false;
        }
        if (!write_signal(manager, NODE_SIGNAL_SPST_B, false)) {
            return false;
        }
        return true;
    case NODE_DOMAIN_SENSOR_3:
        return write_signal(manager, NODE_SIGNAL_SENSOR_3_BUS_ISO, true);
    default:
        return false;
    }
}

static bool switch_domain_off(power_manager_t *manager,
                              node_power_domain_t domain)
{
    domain_control_t control;
    if (get_domain_control(domain, &control)) {
        return write_signal(manager, control.power_enable, false);
    }
    return false;
}

static bool wait_power_good(power_manager_t *manager,
                            node_signal_t pg_signal)
{
    if (manager->hal->gpio_read == NULL || manager->hal->delay_ms == NULL) {
        return false;
    }

    /* Use elapsed time on the board and bound the loop if its clock stops. */
    const bool has_clock = manager->hal->millis != NULL;
    const uint32_t started_ms = has_clock ? manager->hal->millis(manager->hal->ctx) : 0u;
    bool saw_high = false;
    uint32_t high_since_ms = 0u;
    for (uint32_t sample = 0u;
         sample <= POWER_MANAGER_POWER_GOOD_TIMEOUT_MS;
         ++sample) {
        const uint32_t elapsed_ms = has_clock
            ? manager->hal->millis(manager->hal->ctx) - started_ms : sample;
        if (elapsed_ms > POWER_MANAGER_POWER_GOOD_TIMEOUT_MS) {
            break;
        }
        if (manager->hal->gpio_read(manager->hal->ctx, pg_signal)) {
            if (!saw_high) {
                high_since_ms = elapsed_ms;
                saw_high = true;
            }
            if (elapsed_ms - high_since_ms >= POWER_MANAGER_POWER_GOOD_SETTLE_MS) {
                return true;
            }
        } else {
            saw_high = false;
        }
        if (elapsed_ms == POWER_MANAGER_POWER_GOOD_TIMEOUT_MS ||
            sample == POWER_MANAGER_POWER_GOOD_TIMEOUT_MS) {
            break;
        }
        manager->hal->delay_ms(manager->hal->ctx, 1u);
    }
    return false;
}

static bool wait_power_good_low(power_manager_t *manager,
                                node_signal_t pg_signal)
{
    if (manager == NULL || manager->hal == NULL ||
        manager->hal->gpio_read == NULL) {
        return false;
    }

    /* PB3 下降只说明 TP5 已跌破门限，不能据此断言传感器已复位。 */
    if (pg_signal == NODE_SIGNAL_SENSOR_2_PG) {
        node_hal_t *hal = manager->hal;
        if (!hal->millis || !hal->delay_ms) {
            return false;
        }
        uint32_t start = hal->millis(hal->ctx);
        hal->delay_ms(hal->ctx, POWER_MANAGER_POWER_OFF_SETTLE_MS);
        /* 用时间戳消除 HAL_Delay 多等一个 tick 的累积误差。
         * 时钟卡住但延时仍返回时，循环次数也有上限。 */
        for (unsigned n = 0; n <= TP5_OFF_TIMEOUT_MS; ++n) {
            uint32_t elapsed = hal->millis(hal->ctx) - start;
            if (elapsed > TP5_OFF_TIMEOUT_MS) {
                break;
            }
            if (!hal->gpio_read(hal->ctx, pg_signal)) {
                return true;
            }
            if (elapsed == TP5_OFF_TIMEOUT_MS) {
                break;
            }
            hal->delay_ms(hal->ctx, 1u);
        }
        return false;
    }

    if (manager->hal->delay_ms != NULL) {
        manager->hal->delay_ms(manager->hal->ctx,
                               POWER_MANAGER_POWER_OFF_SETTLE_MS);
    }

    for (uint32_t elapsed_ms = 0u;
         elapsed_ms <= POWER_MANAGER_POWER_GOOD_TIMEOUT_MS;
         ++elapsed_ms) {
        if (!manager->hal->gpio_read(manager->hal->ctx, pg_signal)) {
            return true;
        }
        if (elapsed_ms == POWER_MANAGER_POWER_GOOD_TIMEOUT_MS) {
            break;
        }
        if (manager->hal->delay_ms != NULL) {
            manager->hal->delay_ms(manager->hal->ctx, 1u);
        }
    }
    return false;
}

static void mark_domain_unknown(power_manager_t *manager,
                                node_power_domain_t domain)
{
    if (manager != NULL && valid_domain(domain)) {
        invalidate_claim(manager, domain);
        manager->state_unknown[domain] = true;
        manager->reserved[domain] = false;
        manager->reservation_count[domain] = 0u;
        manager->rail_asserted[domain] = true;
        manager->io_fault = true;
    }
}

static bool safely_switch_domain_off(power_manager_t *manager,
                                     node_power_domain_t domain,
                                     bool already_isolated,
                                     bool require_power_good_low)
{
    domain_control_t control;
    if (!get_domain_control(domain, &control)) {
        mark_domain_unknown(manager, domain);
        return false;
    }
    if (!already_isolated && !isolate_domain(manager, domain)) {
        mark_domain_unknown(manager, domain);
        return false;
    }
    if (!prepare_power_down(manager, domain)) {
        mark_domain_unknown(manager, domain);
        return false;
    }

    if (!switch_domain_off(manager, domain)) {
        mark_domain_unknown(manager, domain);
        return false;
    }

    /* EN 拉低后输出电容仍可能有电，必须再读 PG。 */
    if (require_power_good_low &&
        !wait_power_good_low(manager, control.power_good)) {
        mark_domain_unknown(manager, domain);
        return false;
    }

    invalidate_claim(manager, domain);
    manager->enabled[domain] = false;
    manager->state_unknown[domain] = false;
    manager->reserved[domain] = false;
    manager->reservation_count[domain] = 0u;
    manager->rail_asserted[domain] = false;
    return true;
}

void power_manager_init(power_manager_t *manager, node_hal_t *hal)
{
    if (manager == NULL) {
        return;
    }
    memset(manager, 0, sizeof(*manager));
    manager->hal = hal;
    (void)ina3221_standby(&manager->meter, hal);
}

/* 只有本次转换全部读完并确认停机，才允许使用本次电压。 */
static bool check_voltage(power_manager_t *manager, node_power_domain_t domain)
{
    uint8_t bit = (uint8_t)(1u << domain);
    manager->rejected_mask |= bit;
    if (ina3221_measure(&manager->meter, manager->hal) != NODE_OK) {
        return false;
    }
    ina3221_reading_t sample = manager->meter.scan[domain];
    manager->last_load[domain] = sample;
    manager->measured_mask |= bit;
    if ((domain == NODE_DOMAIN_SENSOR_2 && sample.bus_mv < TP5_MIN_MV) ||
        (domain == NODE_DOMAIN_SENSOR_3 && sample.bus_mv < TP10_MIN_MV)) {
        manager->low_voltage_mask |= bit;
        return false;
    }
    manager->rejected_mask &= (uint8_t)~bit;
    return true;
}

bool power_manager_measure_load(power_manager_t *manager, node_power_domain_t domain)
{
    if (!manager || !valid_domain(domain) || !manager->enabled[domain] ||
        !power_manager_load_ready(manager, domain)) {
        return false;
    }
    bool passed = check_voltage(manager, domain);
    /* 风速还有独立的 TP6、TP9 联锁。U61 缺失不阻断这一路。 */
    return (passed || domain == NODE_DOMAIN_SENSOR_1) &&
           power_manager_load_ready(manager, domain);
}

static void write_le32(uint8_t *out, uint32_t value)
{
    for (unsigned i = 0; i < 4u; ++i) {
        out[i] = (uint8_t)(value >> (8u * i));
    }
}

void power_manager_snapshot(const power_manager_t *manager, uint8_t data[72])
{
    data[0] = 1; /* 快照格式版本 */
    data[1] = manager->measured_mask;
    data[2] = manager->low_voltage_mask;
    data[3] = manager->rejected_mask;
    data[4] = manager->meter.identified;
    data[5] = manager->meter.asleep;
    data[6] = (uint8_t)(-manager->meter.last_status);
    data[7] = 0;
    write_le32(data + 8, manager->meter.errors);
    for (unsigned i = 0; i < NODE_DOMAIN_COUNT; ++i) {
        const ina3221_reading_t *sample = &manager->last_load[i];
        uint8_t *p = data + 12 + 20*i;
        write_le32(p, sample->time_ms);
        write_le32(p + 4, sample->bus_mv);
        write_le32(p + 8, sample->shunt_uv);
        write_le32(p + 12, sample->current_ua);
        write_le32(p + 16, sample->power_uw);
    }
}

void power_manager_all_off(power_manager_t *manager)
{
    if (manager == NULL) {
        return;
    }

    /*
     * Use the ordered shutdown path for every domain. This establishes the
     * boot invariant even if the previous reset state left a rail enabled.
     */
    for (node_power_domain_t domain = NODE_DOMAIN_SENSOR_1;
         domain < NODE_DOMAIN_COUNT;
         ++domain) {
        /*
         * Establish safe pin states at boot without waiting on inactive
         * domains. Once this manager has asserted a rail, require PG low.
         */
        (void)safely_switch_domain_off(
            manager, domain, false, domain_is_active(manager, domain));
    }
}

node_status_t power_manager_acquire(power_manager_t *manager,
                                    node_power_domain_t domain,
                                    power_manager_claim_t *claim)
{
    if (manager == NULL || manager->hal == NULL || claim == NULL ||
        domain != NODE_DOMAIN_SENSOR_2) {
        return NODE_ERR_INVALID;
    }
    if (manager->io_fault || manager->state_unknown[domain]) {
        return NODE_ERR_IO;
    }
    if (has_other_active_domain(manager, domain)) {
        return NODE_ERR_STATE;
    }
    if (manager->enabled[domain] || manager->rail_asserted[domain] ||
        manager->reserved[domain] || manager->claim_owner[domain] != NULL) {
        return NODE_ERR_STATE;
    }
    if (!manager->meter.asleep) {
        manager->rejected_mask |= 1u << domain;
        return NODE_ERR_NOT_CONFIGURED;
    }
    /* The gas claim powers the domain for UART. Leave its I2C mux open. */
    if (!write_signal(manager, NODE_SIGNAL_SENSOR_2_BUS_ISO, true)) {
        mark_domain_unknown(manager, domain);
        return NODE_ERR_IO;
    }

    memset(claim, 0, sizeof(*claim));
    claim->manager = manager;
    claim->domain = domain;
    claim->generation = next_claim_generation(manager, domain);
    claim->phase = POWER_MANAGER_CLAIM_RESERVED;
    claim->active = true;
    manager->reserved[domain] = true;
    manager->reservation_count[domain] = 1u;
    manager->claim_owner[domain] = claim;
    return NODE_OK;
}

node_status_t power_manager_release_claim(power_manager_t *manager,
                                          power_manager_claim_t *claim)
{
    if (manager == NULL || claim == NULL || !valid_domain(claim->domain) ||
        !claim_is_valid(manager, claim, claim->domain)) {
        return NODE_ERR_INVALID;
    }
    node_power_domain_t domain = claim->domain;
    if (manager->state_unknown[domain]) {
        return NODE_ERR_IO;
    }
    if (claim->phase != POWER_MANAGER_CLAIM_RESERVED ||
        manager->enabled[domain] || manager->rail_asserted[domain]) {
        return NODE_ERR_STATE;
    }

    invalidate_claim(manager, domain);
    manager->reserved[domain] = false;
    manager->reservation_count[domain] = 0u;
    return NODE_OK;
}

node_status_t power_manager_write_claimed_signal(power_manager_t *manager,
                                                 power_manager_claim_t *claim,
                                                 node_signal_t signal,
                                                 bool level)
{
    if (manager == NULL || manager->hal == NULL ||
        manager->hal->gpio_write == NULL || claim == NULL ||
        !claim_is_valid(manager, claim, NODE_DOMAIN_SENSOR_2)) {
        return NODE_ERR_INVALID;
    }
    if (manager->io_fault || manager->state_unknown[NODE_DOMAIN_SENSOR_2]) {
        return NODE_ERR_IO;
    }
    if (!is_sensor_2_selector_signal(signal)) {
        return NODE_ERR_INVALID;
    }

    switch (signal) {
    case NODE_SIGNAL_SPST_4_INH:
        if (claim->phase == POWER_MANAGER_CLAIM_RESERVED && !level) {
            return NODE_ERR_STATE;
        }
        if (claim->phase == POWER_MANAGER_CLAIM_RAIL_ASSERTED &&
            !level &&
            (!claim->power_good_confirmed ||
             !claim->selector_a_valid ||
             !claim->selector_b_valid)) {
            return NODE_ERR_STATE;
        }
        if (claim->phase == POWER_MANAGER_CLAIM_ENABLED && !level) {
            return NODE_ERR_STATE;
        }
        break;
    case NODE_SIGNAL_SPST_A:
    case NODE_SIGNAL_SPST_B:
        if (!claim->inhibit_asserted) {
            return NODE_ERR_STATE;
        }
        if (claim->phase != POWER_MANAGER_CLAIM_RESERVED && level) {
            return NODE_ERR_STATE;
        }
        break;
    case NODE_SIGNAL_SENSOR_2_EN:
        if (claim->phase != POWER_MANAGER_CLAIM_RESERVED || !level ||
            !claim->inhibit_asserted || !claim->selector_a_valid ||
            !claim->selector_b_valid) {
            return NODE_ERR_STATE;
        }
        break;
    default:
        return NODE_ERR_INVALID;
    }

    if (!manager->hal->gpio_write(manager->hal->ctx, signal, level)) {
        mark_domain_unknown(manager, NODE_DOMAIN_SENSOR_2);
        return NODE_ERR_IO;
    }

    if (signal == NODE_SIGNAL_SPST_4_INH) {
        claim->inhibit_asserted = level;
        if (!level) {
            claim->bus_released = true;
        }
    } else if (signal == NODE_SIGNAL_SPST_A) {
        claim->selector_a_valid = true;
    } else if (signal == NODE_SIGNAL_SPST_B) {
        claim->selector_b_valid = true;
    } else if (signal == NODE_SIGNAL_SENSOR_2_EN && level) {
        manager->rail_asserted[NODE_DOMAIN_SENSOR_2] = true;
        claim->phase = POWER_MANAGER_CLAIM_RAIL_ASSERTED;
        claim->power_good_confirmed = false;
        claim->bus_released = false;
    }
    return NODE_OK;
}

node_status_t power_manager_confirm_claim_power_good(
    power_manager_t *manager,
    power_manager_claim_t *claim)
{
    if (manager == NULL || claim == NULL ||
        !claim_is_valid(manager, claim, NODE_DOMAIN_SENSOR_2)) {
        return NODE_ERR_INVALID;
    }
    if (claim->phase != POWER_MANAGER_CLAIM_RAIL_ASSERTED ||
        !manager->rail_asserted[NODE_DOMAIN_SENSOR_2] ||
        !claim->inhibit_asserted) {
        return NODE_ERR_STATE;
    }
    if (manager->hal == NULL || manager->hal->gpio_read == NULL ||
        manager->hal->delay_ms == NULL) {
        /* A claimed rail must not remain powered after a missing PG hook. */
        return safely_switch_domain_off(manager, NODE_DOMAIN_SENSOR_2, true,
                                        true)
                   ? NODE_ERR_NOT_CONFIGURED
                   : NODE_ERR_IO;
    }
    if (!wait_power_good(manager, NODE_SIGNAL_SENSOR_2_PG)) {
        /* Roll back the asserted rail before exposing the failed claim. */
        return safely_switch_domain_off(manager, NODE_DOMAIN_SENSOR_2, true,
                                        true)
                   ? NODE_ERR_TIMEOUT
                   : NODE_ERR_IO;
    }
    if (!check_voltage(manager, NODE_DOMAIN_SENSOR_2) ||
        !manager->hal->gpio_read(manager->hal->ctx, NODE_SIGNAL_SENSOR_2_PG)) {
        /* U15 仍禁止，气体串口没有接通。 */
        return safely_switch_domain_off(manager, NODE_DOMAIN_SENSOR_2, true, true)
                   ? NODE_ERR_STATE : NODE_ERR_IO;
    }
    claim->power_good_confirmed = true;
    return NODE_OK;
}

node_status_t power_manager_enable(power_manager_t *manager,
                                   node_power_domain_t domain)
{
    if (manager == NULL || manager->hal == NULL || !valid_domain(domain)) {
        return NODE_ERR_INVALID;
    }
    if (manager->io_fault || manager->hal->gpio_write == NULL ||
        manager->hal->prepare_power_down == NULL) {
        return NODE_ERR_IO;
    }

    domain_control_t control;
    if (!get_domain_control(domain, &control)) {
        return NODE_ERR_INVALID;
    }
    if (has_other_active_domain(manager, domain)) {
        return NODE_ERR_STATE;
    }
    if (manager->state_unknown[domain]) {
        return NODE_ERR_IO;
    }
    if (manager->enabled[domain]) {
        return NODE_OK;
    }
    if (manager->reserved[domain] || manager->rail_asserted[domain] ||
        manager->claim_owner[domain] != NULL) {
        return NODE_ERR_STATE;
    }
    if (manager->hal->gpio_read == NULL || manager->hal->delay_ms == NULL) {
        return NODE_ERR_NOT_CONFIGURED;
    }

    if (domain != NODE_DOMAIN_SENSOR_1 && !manager->meter.asleep) {
        manager->rejected_mask |= 1u << domain;
        return NODE_ERR_NOT_CONFIGURED;
    }
    /* The generic entry point is safe even when a caller skips a wrapper. */
    if (!isolate_domain(manager, domain)) {
        mark_domain_unknown(manager, domain);
        return NODE_ERR_IO;
    }
    if (!write_signal(manager, control.power_enable, true)) {
        mark_domain_unknown(manager, domain);
        (void)safely_switch_domain_off(manager, domain, true, true);
        return NODE_ERR_IO;
    }
    manager->rail_asserted[domain] = true;
    if (!wait_power_good(manager, control.power_good)) {
        /*
         * The communication barriers are already asserted. Make the
         * domain-connected pins safe before removing rail power and leave
         * isolation asserted for the next retry.
         */
        if (!safely_switch_domain_off(manager, domain, true, true)) {
            return NODE_ERR_IO;
        }
        return NODE_ERR_TIMEOUT;
    }

    /* PG 稳定后、接通 I²C 分支前，复核负载端电压并再读一次 PG。 */
    if (domain != NODE_DOMAIN_SENSOR_1 &&
        (!check_voltage(manager, domain) ||
         !manager->hal->gpio_read(manager->hal->ctx, control.power_good))) {
        return safely_switch_domain_off(manager, domain, true, true)
                   ? NODE_ERR_STATE : NODE_ERR_IO;
    }

    if (domain == NODE_DOMAIN_SENSOR_1) {
        /* U9 由 TP9 供电。电压上升期间 PB8/PB9 必须保持高阻。 */
        if (manager->hal->connect_wind_uart != NULL &&
            !manager->hal->connect_wind_uart(manager->hal->ctx)) {
            (void)safely_switch_domain_off(manager, domain, false, true);
            return NODE_ERR_IO;
        }
    } else {
        node_signal_t bus = domain == NODE_DOMAIN_SENSOR_2
                                ? NODE_SIGNAL_SENSOR_2_BUS_ISO
                                : NODE_SIGNAL_SENSOR_3_BUS_ISO;
        if (!write_signal(manager, bus, false)) {
            (void)safely_switch_domain_off(manager, domain, false, true);
            return NODE_ERR_IO;
        }
    }
    manager->enabled[domain] = true;
    manager->state_unknown[domain] = false;
    manager->reserved[domain] = false;
    manager->reservation_count[domain] = 0u;
    return NODE_OK;
}

node_status_t power_manager_disable(power_manager_t *manager,
                                    node_power_domain_t domain)
{
    if (manager == NULL || manager->hal == NULL || !valid_domain(domain)) {
        return NODE_ERR_INVALID;
    }
    /*
     * Releasing an already inactive domain is intentionally a pure software
     * no-op. This prevents an error path from toggling another domain's
     * shared selector network merely because it attempted cleanup before a
     * claim or rail-enable transition had completed.
     */
    if (!domain_is_active(manager, domain)) {
        return NODE_OK;
    }
    if (manager->reserved[domain] && !manager->rail_asserted[domain]) {
        /*
         * A pre-rail custom transaction belongs to its claim owner. The
         * owner must explicitly cancel it; another caller cannot terminate
         * the reservation behind its back.
         */
        return NODE_ERR_STATE;
    }
    if (manager->hal->gpio_write == NULL ||
        manager->hal->prepare_power_down == NULL) {
        mark_domain_unknown(manager, domain);
        return NODE_ERR_NOT_CONFIGURED;
    }

    /*
     * Isolation must precede the board hook. The hook may stop drivers and
     * switch pins to analog/high-Z, but it must not be the first shutdown
     * action in a reverse-current-sensitive path.
     */
    if (!safely_switch_domain_off(manager, domain, false, true)) {
        return NODE_ERR_IO;
    }
    return NODE_OK;
}

bool power_manager_is_enabled(const power_manager_t *manager,
                              node_power_domain_t domain)
{
    return manager != NULL && valid_domain(domain) &&
           (manager->enabled[domain] || manager->state_unknown[domain]);
}

bool power_manager_load_ready(const power_manager_t *manager,
                              node_power_domain_t domain)
{
    domain_control_t control;
    return manager != NULL && get_domain_control(domain, &control) &&
           manager->enabled[domain] && !manager->state_unknown[domain] &&
           manager->hal != NULL && manager->hal->gpio_read != NULL &&
           manager->hal->gpio_read(manager->hal->ctx, control.power_good);
}

bool power_manager_is_active(const power_manager_t *manager,
                             node_power_domain_t domain)
{
    return domain_is_active(manager, domain);
}

bool power_manager_has_fault(const power_manager_t *manager)
{
    return manager != NULL && manager->io_fault;
}

node_status_t power_manager_prepare_sensor_1(power_manager_t *manager)
{
    return power_manager_enable(manager, NODE_DOMAIN_SENSOR_1);
}

node_status_t power_manager_prepare_sensor_2(power_manager_t *manager)
{
    return power_manager_enable(manager, NODE_DOMAIN_SENSOR_2);
}

node_status_t power_manager_prepare_sensor_3(power_manager_t *manager)
{
    return power_manager_enable(manager, NODE_DOMAIN_SENSOR_3);
}

node_status_t power_manager_release_sensor_1(power_manager_t *manager)
{
    return power_manager_disable(manager, NODE_DOMAIN_SENSOR_1);
}

node_status_t power_manager_release_sensor_2(power_manager_t *manager)
{
    return power_manager_disable(manager, NODE_DOMAIN_SENSOR_2);
}

node_status_t power_manager_release_sensor_3(power_manager_t *manager)
{
    return power_manager_disable(manager, NODE_DOMAIN_SENSOR_3);
}

node_status_t power_manager_mark_enabled(power_manager_t *manager,
                                          power_manager_claim_t *claim)
{
    if (manager == NULL || claim == NULL ||
        !claim_is_valid(manager, claim, NODE_DOMAIN_SENSOR_2)) {
        return NODE_ERR_INVALID;
    }
    node_power_domain_t domain = claim->domain;
    if (manager->io_fault || manager->state_unknown[domain]) {
        return NODE_ERR_IO;
    }
    if (claim->phase != POWER_MANAGER_CLAIM_RAIL_ASSERTED ||
        !manager->reserved[domain] ||
        manager->reservation_count[domain] != 1u ||
        !manager->rail_asserted[domain] ||
        !claim->power_good_confirmed ||
        !claim->selector_a_valid ||
        !claim->selector_b_valid ||
        !claim->bus_released ||
        claim->inhibit_asserted) {
        /*
         * Committing without a complete Sensor 2 transaction would make a
         * partially selected or unverified rail look ready to the scheduler.
         */
        return NODE_ERR_STATE;
    }
    manager->enabled[domain] = true;
    manager->reserved[domain] = false;
    manager->reservation_count[domain] = 0u;
    claim->phase = POWER_MANAGER_CLAIM_ENABLED;
    return NODE_OK;
}
