#include <assert.h>
#include "mock_ina3221.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "gas_module.h"
#include "power_manager.h"

typedef struct {
    bool gpio_level[NODE_SIGNAL_COUNT];
    bool rail_on[NODE_DOMAIN_COUNT];
    bool power_good;
    bool power_good_stuck_high;
    bool power_good_bounces;
    uint32_t now_ms;
    uint32_t off_ms;
    uint32_t hold_ms;
    unsigned extra_tick;
    unsigned delay_calls;
    bool frozen;
    uint32_t enable_ms;
    uint32_t sensor_3_bus_on_ms;
    bool gpio_write_fail;
    node_signal_t gpio_write_fail_signal;
    bool power_down_prepare_fail;
    bool power_down_prepared[NODE_DOMAIN_COUNT];
    bool power_down_high_z[NODE_DOMAIN_COUNT];
    node_signal_t writes[96];
    bool write_levels[96];
    size_t write_count;
} mock_context_t;

static uint32_t mock_millis(void *context)
{
    return ((mock_context_t *)context)->now_ms;
}

static void mock_delay(void *context, uint32_t delay_ms)
{
    mock_context_t *mock = context;
    ++mock->delay_calls;
    if (!mock->frozen) {
        mock->now_ms += delay_ms + mock->extra_tick;
    }
}

static bool power_signal_domain(node_signal_t signal,
                                node_power_domain_t *domain)
{
    if (domain == NULL) {
        return false;
    }
    switch (signal) {
    case NODE_SIGNAL_SENSOR_2_EN:
        *domain = NODE_DOMAIN_SENSOR_2;
        return true;
    case NODE_SIGNAL_SENSOR_3_EN:
        *domain = NODE_DOMAIN_SENSOR_3;
        return true;
    case NODE_SIGNAL_SENSOR_1_EN:
        *domain = NODE_DOMAIN_SENSOR_1;
        return true;
    default:
        return false;
    }
}

static bool mock_gpio_write(void *context,
                            node_signal_t signal,
                            bool level)
{
    mock_context_t *mock = (mock_context_t *)context;
    if (mock == NULL || signal >= NODE_SIGNAL_COUNT) {
        return false;
    }

    if (mock->write_count < sizeof(mock->writes) / sizeof(mock->writes[0])) {
        mock->writes[mock->write_count] = signal;
        mock->write_levels[mock->write_count] = level;
        ++mock->write_count;
    }

    node_power_domain_t domain;
    if (!level && power_signal_domain(signal, &domain)) {
        assert(mock->power_down_prepared[domain]);
        assert(mock->power_down_high_z[domain]);
    }

    /*
     * A failed board write must not update the simulated physical state.
     * This keeps the mock useful for reverse-leakage failure tests.
     */
    if (mock->gpio_write_fail && signal == mock->gpio_write_fail_signal) {
        return false;
    }

    if (level && power_signal_domain(signal, &domain)) {
        mock->power_down_high_z[domain] = false;
        mock->rail_on[domain] = true;
        mock->enable_ms = mock->now_ms;
    } else if (!level && power_signal_domain(signal, &domain)) {
        mock->rail_on[domain] = false;
        mock->off_ms = mock->now_ms;
    }
    if (signal == NODE_SIGNAL_SENSOR_3_BUS_ISO && !level) {
        mock->sensor_3_bus_on_ms = mock->now_ms;
    }
    mock->gpio_level[signal] = level;
    return true;
}

static bool mock_gpio_read(void *context, node_signal_t signal)
{
    mock_context_t *mock = (mock_context_t *)context;
    if (mock == NULL || signal >= NODE_SIGNAL_COUNT) {
        return false;
    }
    if (signal == NODE_SIGNAL_SENSOR_1_PG ||
        signal == NODE_SIGNAL_SENSOR_2_PG ||
        signal == NODE_SIGNAL_SENSOR_3_PG) {
        node_power_domain_t domain =
            signal == NODE_SIGNAL_SENSOR_1_PG
                ? NODE_DOMAIN_SENSOR_1
                : signal == NODE_SIGNAL_SENSOR_2_PG
                      ? NODE_DOMAIN_SENSOR_2
                      : NODE_DOMAIN_SENSOR_3;
        if (!mock->rail_on[domain]) {
            return mock->power_good_stuck_high || mock->now_ms - mock->off_ms < mock->hold_ms;
        }
        uint32_t since_enable_ms = mock->now_ms - mock->enable_ms;
        bool bounce_low = mock->power_good_bounces && since_enable_ms == 2u;
        return mock->power_good && !bounce_low;
    }
    return mock->gpio_level[signal];
}

static bool mock_prepare_power_down(void *context,
                                    node_power_domain_t domain)
{
    mock_context_t *mock = (mock_context_t *)context;
    if (mock == NULL || domain >= NODE_DOMAIN_COUNT) {
        return false;
    }
    mock->power_down_prepared[domain] = true;
    if (!mock->power_down_prepare_fail) {
        mock->power_down_high_z[domain] = true;
    }
    return !mock->power_down_prepare_fail;
}

static node_hal_t make_hal(mock_context_t *mock)
{
    node_hal_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.ctx = mock;
    hal.millis = mock_millis;
    hal.i2c_write = mock_ina_write;
    hal.i2c_write_read = mock_ina_read;
    hal.delay_ms = mock_delay;
    hal.gpio_write = mock_gpio_write;
    hal.gpio_read = mock_gpio_read;
    hal.prepare_power_down = mock_prepare_power_down;
    return hal;
}

static void reset_events(mock_context_t *mock)
{
    mock->write_count = 0u;
    memset(mock->writes, 0, sizeof(mock->writes));
    memset(mock->write_levels, 0, sizeof(mock->write_levels));
}

static bool has_write(const mock_context_t *mock,
                      node_signal_t signal,
                      bool level)
{
    for (size_t index = 0u; index < mock->write_count; ++index) {
        if (mock->writes[index] == signal &&
            mock->write_levels[index] == level) {
            return true;
        }
    }
    return false;
}

static void select_claimed_channel(node_hal_t *hal,
                                   power_manager_t *manager,
                                   power_manager_claim_t *claim,
                                   uint8_t channel)
{
    assert(power_manager_acquire(manager, NODE_DOMAIN_SENSOR_2, claim) ==
           NODE_OK);
    assert(gas_module_select_channel_managed(hal, claim, channel) == NODE_OK);
}

static void power_claimed_sensor_2_on(node_hal_t *hal,
                                      power_manager_t *manager,
                                      power_manager_claim_t *claim)
{
    assert(power_manager_write_claimed_signal(
               manager, claim, NODE_SIGNAL_SENSOR_2_EN, true) == NODE_OK);
    assert(power_manager_confirm_claim_power_good(manager, claim) == NODE_OK);
    assert(gas_module_release_managed(hal, claim) == NODE_OK);
    assert(power_manager_mark_enabled(manager, claim) == NODE_OK);
}

static void test_generic_domains_are_mutually_exclusive(void)
{
    for (node_power_domain_t active = NODE_DOMAIN_SENSOR_1;
         active < NODE_DOMAIN_COUNT;
         ++active) {
        mock_context_t mock;
        memset(&mock, 0, sizeof(mock));
        mock.power_good = true;
        node_hal_t hal = make_hal(&mock);
        power_manager_t manager;
        power_manager_init(&manager, &hal);
        power_manager_all_off(&manager);
        reset_events(&mock);

        assert(power_manager_enable(&manager, active) == NODE_OK);
        assert(power_manager_is_enabled(&manager, active));
        for (node_power_domain_t target = NODE_DOMAIN_SENSOR_1;
             target < NODE_DOMAIN_COUNT;
             ++target) {
            if (target != active) {
                assert(power_manager_enable(&manager, target) ==
                       NODE_ERR_STATE);
                assert(!power_manager_is_enabled(&manager, target));
            }
        }
        assert(power_manager_disable(&manager, active) == NODE_OK);
        assert(!power_manager_is_active(&manager, active));
        assert(!power_manager_has_fault(&manager));
    }
}

static void test_claim_has_single_owner_and_phase_guards(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    mock.power_good = true;
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);

    power_manager_claim_t owner;
    power_manager_claim_t second_owner;
    assert(power_manager_acquire(&manager, NODE_DOMAIN_SENSOR_2, &owner) ==
           NODE_OK);
    assert(power_manager_acquire(&manager, NODE_DOMAIN_SENSOR_2,
                                 &second_owner) == NODE_ERR_STATE);
    assert(power_manager_write_claimed_signal(
               &manager, &owner, NODE_SIGNAL_SPST_A, false) ==
           NODE_ERR_STATE);
    assert(power_manager_write_claimed_signal(
               &manager, &second_owner, NODE_SIGNAL_SPST_4_INH, true) ==
           NODE_ERR_INVALID);
    assert(power_manager_release_claim(&manager, &second_owner) ==
           NODE_ERR_INVALID);
    assert(manager.reserved[NODE_DOMAIN_SENSOR_2]);
    assert(manager.reservation_count[NODE_DOMAIN_SENSOR_2] == 1u);
    assert(power_manager_release_claim(&manager, &owner) == NODE_OK);
    assert(!manager.reserved[NODE_DOMAIN_SENSOR_2]);
    assert(manager.reservation_count[NODE_DOMAIN_SENSOR_2] == 0u);

    power_manager_claim_t sequence_claim;
    assert(power_manager_acquire(&manager, NODE_DOMAIN_SENSOR_2,
                                 &sequence_claim) == NODE_OK);
    assert(power_manager_write_claimed_signal(
               &manager, &sequence_claim, NODE_SIGNAL_SPST_4_INH, true) ==
           NODE_OK);
    assert(power_manager_write_claimed_signal(
               &manager, &sequence_claim, NODE_SIGNAL_SENSOR_2_EN, true) ==
           NODE_ERR_STATE);
    assert(power_manager_write_claimed_signal(
               &manager, &sequence_claim, NODE_SIGNAL_SPST_A, false) ==
           NODE_OK);
    assert(power_manager_write_claimed_signal(
               &manager, &sequence_claim, NODE_SIGNAL_SPST_B, false) ==
           NODE_OK);
    assert(power_manager_write_claimed_signal(
               &manager, &sequence_claim, NODE_SIGNAL_SENSOR_2_EN, true) ==
           NODE_OK);
    assert(power_manager_write_claimed_signal(
               &manager, &sequence_claim, NODE_SIGNAL_SPST_4_INH, false) ==
           NODE_ERR_STATE);
    assert(power_manager_mark_enabled(&manager, &sequence_claim) ==
           NODE_ERR_STATE);
    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_2) == NODE_OK);
}

static void test_valid_custom_gas_sequence_can_commit(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    mock.power_good = true;
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);
    reset_events(&mock);

    power_manager_claim_t claim;
    select_claimed_channel(&hal, &manager, &claim, 2u);
    power_claimed_sensor_2_on(&hal, &manager, &claim);

    assert(power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_2));
    assert(power_manager_is_enabled(&manager, NODE_DOMAIN_SENSOR_2));
    assert(claim.phase == POWER_MANAGER_CLAIM_ENABLED);
    assert(has_write(&mock, NODE_SIGNAL_SENSOR_2_EN, true));

    assert(power_manager_write_claimed_signal(
               &manager, &claim, NODE_SIGNAL_SPST_A, true) ==
           NODE_ERR_STATE);
    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_2) == NODE_OK);
    assert(!power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_2));
}

static void test_claim_cannot_be_released_after_rail_assertion(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    mock.power_good = true;
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);
    reset_events(&mock);

    power_manager_claim_t claim;
    select_claimed_channel(&hal, &manager, &claim, 0u);
    assert(power_manager_write_claimed_signal(
               &manager, &claim, NODE_SIGNAL_SENSOR_2_EN, true) == NODE_OK);
    assert(power_manager_release_claim(&manager, &claim) == NODE_ERR_STATE);
    assert(manager.reserved[NODE_DOMAIN_SENSOR_2]);
    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_2) == NODE_OK);
    assert(!claim.active);
    assert(!manager.reserved[NODE_DOMAIN_SENSOR_2]);
}

static void test_managed_poll_requires_a_completed_transaction(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    mock.power_good = true;
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);

    gas_module_config_t config;
    gas_module_config_set_huashenke_defaults(&config, NODE_GAS_CO);
    gas_module_reading_t reading;
    power_manager_claim_t claim;
    assert(power_manager_acquire(&manager, NODE_DOMAIN_SENSOR_2, &claim) ==
           NODE_OK);
    assert(gas_module_poll_managed(&hal, &claim, &config, &reading) ==
           NODE_ERR_INVALID);
    assert(power_manager_release_claim(&manager, &claim) == NODE_OK);
}

static void test_claimed_signal_fail_stop_and_shutdown(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    mock.power_good = true;
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);
    reset_events(&mock);

    power_manager_claim_t claim;
    assert(power_manager_acquire(&manager, NODE_DOMAIN_SENSOR_2, &claim) ==
           NODE_OK);
    mock.gpio_write_fail = true;
    mock.gpio_write_fail_signal = NODE_SIGNAL_SPST_4_INH;
    assert(gas_module_select_channel_managed(&hal, &claim, 0u) ==
           NODE_ERR_IO);
    assert(!has_write(&mock, NODE_SIGNAL_SPST_A, false));
    assert(manager.state_unknown[NODE_DOMAIN_SENSOR_2]);
}

static void test_power_good_timeout_is_fail_closed(void)
{
    for (node_power_domain_t domain = NODE_DOMAIN_SENSOR_1;
         domain <= NODE_DOMAIN_SENSOR_2;
         ++domain) {
        mock_context_t mock;
        memset(&mock, 0, sizeof(mock));
        mock.power_good = false;
        node_hal_t hal = make_hal(&mock);
        power_manager_t manager;
        power_manager_init(&manager, &hal);
        power_manager_all_off(&manager);

        assert(power_manager_enable(&manager, domain) == NODE_ERR_TIMEOUT);
        assert(!power_manager_is_enabled(&manager, domain));
        assert(!power_manager_is_active(&manager, domain));
        assert(!manager.state_unknown[domain]);
        assert(!manager.reserved[domain]);
        assert(!manager.rail_asserted[domain]);
        assert(!power_manager_has_fault(&manager));
    }
}

static void test_boot_all_off_does_not_treat_floating_pg_as_fault(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    mock.power_good_stuck_high = true;
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);

    power_manager_all_off(&manager);
    assert(!power_manager_has_fault(&manager));
    assert(!power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_1));
    assert(!power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_2));
}

static void test_claim_power_good_timeout_releases_asserted_rail(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    mock.power_good = false;
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);

    power_manager_claim_t claim;
    select_claimed_channel(&hal, &manager, &claim, 0u);
    assert(power_manager_write_claimed_signal(
               &manager, &claim, NODE_SIGNAL_SENSOR_2_EN, true) == NODE_OK);

    assert(power_manager_confirm_claim_power_good(&manager, &claim) ==
           NODE_ERR_TIMEOUT);
    assert(has_write(&mock, NODE_SIGNAL_SENSOR_2_EN, false));
    assert(!power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_2));
    assert(!manager.state_unknown[NODE_DOMAIN_SENSOR_2]);
    assert(!claim.active);
}

static void test_claim_power_good_timeout_latches_failed_shutdown(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    mock.power_good = true;
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);

    power_manager_claim_t claim;
    select_claimed_channel(&hal, &manager, &claim, 1u);
    assert(power_manager_write_claimed_signal(
               &manager, &claim, NODE_SIGNAL_SENSOR_2_EN, true) == NODE_OK);
    mock.power_good = false;
    mock.power_good_stuck_high = true;

    assert(power_manager_confirm_claim_power_good(&manager, &claim) ==
           NODE_ERR_IO);
    assert(has_write(&mock, NODE_SIGNAL_SENSOR_2_EN, false));
    assert(manager.state_unknown[NODE_DOMAIN_SENSOR_2]);
    assert(manager.rail_asserted[NODE_DOMAIN_SENSOR_2]);
    assert(power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_2));
    assert(power_manager_has_fault(&manager));
    assert(!claim.active);
}

static void test_claim_power_good_without_feedback_latches_unknown_state(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);
    hal.gpio_read = NULL;

    power_manager_claim_t claim;
    select_claimed_channel(&hal, &manager, &claim, 2u);
    assert(power_manager_write_claimed_signal(
               &manager, &claim, NODE_SIGNAL_SENSOR_2_EN, true) == NODE_OK);

    assert(power_manager_confirm_claim_power_good(&manager, &claim) ==
           NODE_ERR_IO);
    assert(has_write(&mock, NODE_SIGNAL_SENSOR_2_EN, false));
    assert(manager.state_unknown[NODE_DOMAIN_SENSOR_2]);
    assert(manager.rail_asserted[NODE_DOMAIN_SENSOR_2]);
    assert(power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_2));
    assert(!claim.active);
}

static void test_sensor_3_qualifies_load_feedback_and_shuts_down(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);

    assert(power_manager_enable(&manager, NODE_DOMAIN_SENSOR_3) ==
           NODE_ERR_TIMEOUT);
    assert(mock.sensor_3_bus_on_ms == 0u);
    assert(!mock.rail_on[NODE_DOMAIN_SENSOR_3]);
    assert(!power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_3));

    mock.power_good = true;
    mock.power_good_bounces = true;
    assert(power_manager_enable(&manager, NODE_DOMAIN_SENSOR_3) == NODE_OK);
    assert(power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_3));
    /* A low sample at 2 ms restarts the 5 ms high qualification at 3 ms. */
    assert(mock.sensor_3_bus_on_ms - mock.enable_ms == 8u);
    assert(power_manager_load_ready(&manager, NODE_DOMAIN_SENSOR_3));
    mock.power_good = false;
    assert(!power_manager_load_ready(&manager, NODE_DOMAIN_SENSOR_3));
    reset_events(&mock);
    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_3) == NODE_OK);
    assert(mock.writes[0] == NODE_SIGNAL_SENSOR_3_BUS_ISO);
    assert(mock.write_levels[0]);
    assert(mock.writes[1] == NODE_SIGNAL_SENSOR_3_EN);
    assert(!mock.write_levels[1]);
    assert(!power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_3));
}

static void test_power_down_failure_preserves_unknown_active_state(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    mock.power_good = true;
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);
    assert(power_manager_enable(&manager, NODE_DOMAIN_SENSOR_2) == NODE_OK);
    reset_events(&mock);

    mock.power_down_prepare_fail = true;
    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_2) ==
           NODE_ERR_IO);
    assert(manager.state_unknown[NODE_DOMAIN_SENSOR_2]);
    assert(manager.rail_asserted[NODE_DOMAIN_SENSOR_2]);
    assert(power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_2));
    assert(!has_write(&mock, NODE_SIGNAL_SENSOR_2_EN, false));
}

static void test_power_off_feedback_failure_preserves_occupancy(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    mock.power_good = true;
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);
    assert(power_manager_enable(&manager, NODE_DOMAIN_SENSOR_1) == NODE_OK);
    reset_events(&mock);

    mock.power_good_stuck_high = true;
    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_1) ==
           NODE_ERR_IO);
    assert(manager.state_unknown[NODE_DOMAIN_SENSOR_1]);
    assert(manager.rail_asserted[NODE_DOMAIN_SENSOR_1]);
    assert(power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_1));
    assert(power_manager_enable(&manager, NODE_DOMAIN_SENSOR_2) ==
           NODE_ERR_IO);
}

static void test_gpio_failure_during_enable_latches_fault(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    mock.power_good = true;
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);

    mock.gpio_write_fail = true;
    mock.gpio_write_fail_signal = NODE_SIGNAL_SENSOR_1_EN;
    assert(power_manager_enable(&manager, NODE_DOMAIN_SENSOR_1) ==
           NODE_ERR_IO);
    assert(manager.state_unknown[NODE_DOMAIN_SENSOR_1]);
    assert(power_manager_has_fault(&manager));
    assert(power_manager_is_active(&manager, NODE_DOMAIN_SENSOR_1));
}

static void test_inactive_release_does_not_toggle_hardware(void)
{
    mock_context_t mock;
    memset(&mock, 0, sizeof(mock));
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    power_manager_all_off(&manager);
    reset_events(&mock);

    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_2) == NODE_OK);
    assert(mock.write_count == 0u);
}

static void test_tp5_deadline(void)
{
    for (unsigned trial = 0; trial < 4; ++trial) {
        mock_context_t mock = {.power_good = true};
        node_hal_t hal = make_hal(&mock);
        power_manager_t manager;
        power_manager_init(&manager, &hal);
        assert(power_manager_enable(&manager, NODE_DOMAIN_SENSOR_2) == NODE_OK);
        mock.now_ms = UINT32_MAX - 10u;
        mock.hold_ms = trial == 0 ? 80 : trial == 1 ? 150 : 151;
        mock.extra_tick = 1;
        mock.frozen = trial == 3;
        mock.delay_calls = 0;
        node_status_t status = power_manager_disable(&manager, NODE_DOMAIN_SENSOR_2);
        assert(status == (trial <= 1 ? NODE_OK : NODE_ERR_IO));
        assert(manager.io_fault == (trial >= 2));
        assert(mock.delay_calls <= TP5_OFF_TIMEOUT_MS + 2);
        if (!mock.frozen) {
            assert(mock.now_ms - mock.off_ms == (trial == 0 ? 80 : 150));
        }
    }
}

static void test_monitor_blocks_weak_rails(void)
{
    mock_context_t mock = {.power_good = true};
    node_hal_t hal = make_hal(&mock);
    power_manager_t manager;
    power_manager_init(&manager, &hal);
    mock_tp5_mv = 4792;
    assert(power_manager_enable(&manager, NODE_DOMAIN_SENSOR_2) == NODE_ERR_STATE);
    assert(!has_write(&mock, NODE_SIGNAL_SENSOR_2_BUS_ISO, false));
    assert(!mock.rail_on[1] && (manager.low_voltage_mask & 2u));
    power_manager_claim_t claim;
    select_claimed_channel(&hal, &manager, &claim, 0u);
    assert(power_manager_write_claimed_signal(
               &manager, &claim, NODE_SIGNAL_SENSOR_2_EN, true) == NODE_OK);
    assert(power_manager_confirm_claim_power_good(&manager, &claim) == NODE_ERR_STATE);
    assert(!mock.rail_on[1] && !claim.active && !manager.io_fault);
    mock_tp5_mv = 4800;
    assert(power_manager_prepare_sensor_2(&manager) == NODE_OK);
    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_2) == NODE_OK);
    mock_tp5_mv = 5000;
    mock_tp10_mv = 3096;
    assert(power_manager_prepare_sensor_3(&manager) == NODE_ERR_STATE);
    assert(!mock.rail_on[2] && (manager.low_voltage_mask & 4u));
    mock_tp10_mv = 3104;
    assert(power_manager_prepare_sensor_3(&manager) == NODE_OK);
    assert(power_manager_disable(&manager, NODE_DOMAIN_SENSOR_3) == NODE_OK);
    mock_tp10_mv = 3296;
    hal.i2c_write_read = NULL;
    power_manager_init(&manager, &hal);
    reset_events(&mock);
    assert(power_manager_prepare_sensor_2(&manager) == NODE_ERR_NOT_CONFIGURED);
    assert(power_manager_prepare_sensor_3(&manager) == NODE_ERR_NOT_CONFIGURED);
    assert(!has_write(&mock, NODE_SIGNAL_SENSOR_2_EN, true));
    assert(!has_write(&mock, NODE_SIGNAL_SENSOR_3_EN, true));
}

int main(void)
{
    test_tp5_deadline();
    test_monitor_blocks_weak_rails();
    test_generic_domains_are_mutually_exclusive();
    test_claim_has_single_owner_and_phase_guards();
    test_valid_custom_gas_sequence_can_commit();
    test_claim_cannot_be_released_after_rail_assertion();
    test_managed_poll_requires_a_completed_transaction();
    test_claimed_signal_fail_stop_and_shutdown();
    test_power_good_timeout_is_fail_closed();
    test_boot_all_off_does_not_treat_floating_pg_as_fault();
    test_claim_power_good_timeout_releases_asserted_rail();
    test_claim_power_good_timeout_latches_failed_shutdown();
    test_claim_power_good_without_feedback_latches_unknown_state();
    test_sensor_3_qualifies_load_feedback_and_shuts_down();
    test_power_down_failure_preserves_unknown_active_state();
    test_power_off_feedback_failure_preserves_occupancy();
    test_gpio_failure_during_enable_latches_fault();
    test_inactive_release_does_not_toggle_hardware();
    puts("power_manager tests: PASS");
    return 0;
}
