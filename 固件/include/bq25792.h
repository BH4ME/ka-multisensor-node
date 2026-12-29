#ifndef BQ25792_COMPAT_H
#define BQ25792_COMPAT_H

/*
 * The populated charger is BQ25798. Keep this include path as a thin
 * compatibility shim for older integrations; new code should include
 * bq25798.h and use the bq25798_* API.
 */
#include "bq25798.h"

static inline void bq25792_profile_from_node_config(
    const node_config_t *config,
    bq25792_profile_t *profile)
{
    bq25798_profile_from_node_config(config, profile);
}

static inline node_status_t bq25792_init(bq25792_t *pmic, node_hal_t *hal)
{
    return bq25798_init(pmic, hal);
}

static inline node_status_t bq25792_apply_lifepo4_2s(
    bq25792_t *pmic,
    node_hal_t *hal,
    const bq25792_profile_t *profile)
{
    return bq25798_apply_lifepo4_2s(pmic, hal, profile);
}

static inline node_status_t bq25792_set_charge_enabled(node_hal_t *hal,
                                                        bool enabled)
{
    return bq25798_set_charge_enabled(hal, enabled);
}

static inline node_status_t bq25792_read_battery(bq25792_t *pmic,
                                                 node_hal_t *hal,
                                                 int32_t *battery_mv,
                                                 int32_t *battery_ma)
{
    return bq25798_read_battery(pmic, hal, battery_mv, battery_ma);
}

#endif
