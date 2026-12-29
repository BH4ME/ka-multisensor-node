#ifndef POWER_MANAGER_H
#define POWER_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

#include "hal_port.h"
#include "ina3221.h"

/*
 * v2.8 senses all three rails after their protection devices. A high PG
 * must persist for 5 ms before the corresponding sensor can be used.
 */
#define POWER_MANAGER_POWER_GOOD_SETTLE_MS 5u
#define POWER_MANAGER_POWER_GOOD_TIMEOUT_MS 100u
#define POWER_MANAGER_POWER_OFF_SETTLE_MS 5u
#define TP5_OFF_TIMEOUT_MS 150u
/* 负载侧工程筛查线，不能代替模块自身的欠压保护。 */
#define TP5_MIN_MV 4800
#define TP10_MIN_MV 3100

typedef struct power_manager power_manager_t;

typedef enum {
    POWER_MANAGER_CLAIM_INVALID = 0,
    POWER_MANAGER_CLAIM_RESERVED,
    POWER_MANAGER_CLAIM_RAIL_ASSERTED,
    POWER_MANAGER_CLAIM_ENABLED
} power_manager_claim_phase_t;

/*
 * A claim is an address-bound transaction handle. The manager records the
 * exact handle that owns a domain, so a second caller cannot reuse the same
 * manager object to change U15 or commit another caller's transaction.
 */
typedef struct {
    power_manager_t *manager;
    node_power_domain_t domain;
    uint32_t generation;
    power_manager_claim_phase_t phase;
    bool active;
    bool inhibit_asserted;
    bool selector_a_valid;
    bool selector_b_valid;
    bool power_good_confirmed;
    bool bus_released;
} power_manager_claim_t;

struct power_manager {
    node_hal_t *hal;
    ina3221_t meter;
    /* 各域上电时的最后一个读数，三者可能来自不同时间。 */
    ina3221_reading_t last_load[NODE_DOMAIN_COUNT];
    uint8_t measured_mask;
    uint8_t low_voltage_mask;   /* 累计欠压，复位清除。 */
    uint8_t rejected_mask;      /* 最近一次校验未通过的域。 */
    bool enabled[NODE_DOMAIN_COUNT];
    /*
     * True means the rail cannot be proven off after a control failure.
     * Treat this state as active so callers never schedule STOP2 or another
     * sensor transaction while the physical rail state is unknown.
    */
    bool state_unknown[NODE_DOMAIN_COUNT];
    /*
     * True while a custom claim owns the domain before it is committed as
     * enabled. The owner is recorded in claim_owner below.
     */
    bool reserved[NODE_DOMAIN_COUNT];
    /*
     * Kept as a diagnostic invariant for compatibility with existing status
     * instrumentation. A domain has at most one live claim, so the value is
     * either zero or one; nested claims are rejected.
     */
    uint8_t reservation_count[NODE_DOMAIN_COUNT];
    /*
     * True after the corresponding power-enable control has been accepted by
     * the board callback. This prevents an early claim release from making a
     * physically powered domain look idle.
     */
    bool rail_asserted[NODE_DOMAIN_COUNT];
    bool io_fault;
    power_manager_claim_t *claim_owner[NODE_DOMAIN_COUNT];
    uint32_t claim_generation[NODE_DOMAIN_COUNT];
};

void power_manager_init(power_manager_t *manager, node_hal_t *hal);
/* 仅供已启用域通信前复测。失败后调用者必须执行隔离、关电。 */
bool power_manager_measure_load(power_manager_t *manager, node_power_domain_t domain);
/* 本地只读快照，不会使能电源或重启转换。 */
void power_manager_snapshot(const power_manager_t *manager, uint8_t data[72]);
void power_manager_all_off(power_manager_t *manager);
node_status_t power_manager_enable(power_manager_t *manager, node_power_domain_t domain);
node_status_t power_manager_disable(power_manager_t *manager, node_power_domain_t domain);
bool power_manager_is_enabled(const power_manager_t *manager, node_power_domain_t domain);
/* Check PG again before communicating with an enabled domain. */
bool power_manager_load_ready(const power_manager_t *manager,
                              node_power_domain_t domain);
bool power_manager_is_active(const power_manager_t *manager,
                             node_power_domain_t domain);
bool power_manager_has_fault(const power_manager_t *manager);

/*
 * Reserve a domain before a caller performs a custom hardware power-up
 * sequence. The caller supplies storage for the transaction handle and must
 * pass the same handle to every subsequent custom operation.
 */
node_status_t power_manager_acquire(power_manager_t *manager,
                                    node_power_domain_t domain,
                                    power_manager_claim_t *claim);

/*
 * Cancel a reservation when a custom sequence aborts before the rail is
 * asserted. A claim whose rail is already on must be closed by
 * power_manager_disable().
 */
node_status_t power_manager_release_claim(power_manager_t *manager,
                                          power_manager_claim_t *claim);

/*
 * Write a power-domain control signal from a custom sequence after it has
 * acquired the corresponding domain. The phase rules enforce
 * INH -> A/B -> PB12 -> TP5 Power-Good -> INH release for Sensor 2.
 */
node_status_t power_manager_write_claimed_signal(power_manager_t *manager,
                                                 power_manager_claim_t *claim,
                                                 node_signal_t signal,
                                                 bool level);

/*
 * Confirm Sensor 2 Power-Good for a live claim. This is deliberately owned by
 * the power manager so mark_enabled() cannot be reached without the same
 * bounded feedback check used by generic power-up.
 * A failed confirmation also attempts the ordered rail shutdown; if that
 * shutdown cannot prove the rail is off, the domain is latched as unknown.
 */
node_status_t power_manager_confirm_claim_power_good(
    power_manager_t *manager,
    power_manager_claim_t *claim);

/*
 * 先令总线静默，再使能电源，等负载侧 PG 连续有效 5 ms 后通信。
 * 风速的 U9 由 TP9_OK 控制，PB2 同时确认 TP6 和 TP9。
 * SPS30、SDP33 分别用 PF0、PF1 接通 U12。只有气体采样允许释放 U15。
 */
node_status_t power_manager_prepare_sensor_1(power_manager_t *manager);
node_status_t power_manager_prepare_sensor_2(power_manager_t *manager);
node_status_t power_manager_prepare_sensor_3(power_manager_t *manager);
node_status_t power_manager_release_sensor_1(power_manager_t *manager);
node_status_t power_manager_release_sensor_2(power_manager_t *manager);
node_status_t power_manager_release_sensor_3(power_manager_t *manager);

/*
 * The gas path has a custom U15 channel-selection sequence, so it commits
 * the domain as enabled only after its claim has completed the required
 * selector, rail, Power-Good, and bus-release phases.
 */
node_status_t power_manager_mark_enabled(power_manager_t *manager,
                                          power_manager_claim_t *claim);

#endif
