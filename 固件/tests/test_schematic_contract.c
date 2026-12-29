#include <assert.h>
#include <stddef.h>
#include <string.h>

#include "../board/stm32u073/stm32u073_schematic_contract.h"

static const stm32u073_signal_contract_t *
find_signal_contract(node_signal_t signal)
{
    return stm32u073_signal_contract(signal);
}

static void test_stm32u073_package_mapping(void)
{
    const stm32u073_signal_contract_t *en_2 =
        find_signal_contract(NODE_SIGNAL_SENSOR_2_EN);
    const stm32u073_signal_contract_t *en_3 =
        find_signal_contract(NODE_SIGNAL_SENSOR_3_EN);
    const stm32u073_signal_contract_t *en_1 =
        find_signal_contract(NODE_SIGNAL_SENSOR_1_EN);
    const stm32u073_signal_contract_t *rs485_de =
        find_signal_contract(NODE_SIGNAL_RS485_DE);
    const stm32u073_signal_contract_t *rs485_re =
        find_signal_contract(NODE_SIGNAL_RS485_RE);
    const stm32u073_signal_contract_t *sensor_2_iso =
        find_signal_contract(NODE_SIGNAL_SENSOR_2_BUS_ISO);
    const stm32u073_signal_contract_t *sensor_3_iso =
        find_signal_contract(NODE_SIGNAL_SENSOR_3_BUS_ISO);

    assert(en_2 != NULL && en_2->mcu_package_pin == 25u);
    assert(en_3 != NULL && en_3->mcu_package_pin == 26u);
    assert(en_1 != NULL && en_1->mcu_package_pin == 27u);
    assert(rs485_de != NULL && rs485_de->mcu_package_pin == 19u);
    assert(rs485_re != NULL && rs485_re->mcu_package_pin == 19u);
    assert(sensor_2_iso != NULL && sensor_2_iso->mcu_package_pin == 5u);
    assert(sensor_3_iso != NULL && sensor_3_iso->mcu_package_pin == 6u);

    assert(strcmp(rs485_de->net_name, "USART3_RTS_DE") == 0);
    assert(strcmp(rs485_re->net_name, "USART3_RTS_DE") == 0);
    assert(strcmp(sensor_2_iso->net_name, "I2C2_SENSOR_2_BUS_EN") == 0);
    assert(strcmp(sensor_3_iso->net_name, "I2C2_SENSOR_3_BUS_EN") == 0);

    assert(strcmp(en_1->net_name, "5V_SENSOR_1_EN") == 0);
    assert(strcmp(en_2->net_name, "5V_SENSOR_2_EN") == 0);
    assert(strcmp(en_3->net_name, "3.3V_SENSOR_3_EN") == 0);
    assert(en_1->active_high && !en_1->safe_level);
    assert(find_signal_contract(NODE_SIGNAL_SENSOR_1_PG)->mcu_package_pin == 20u);
    assert(find_signal_contract(NODE_SIGNAL_SPST_4_INH)->safe_level);
    assert(!find_signal_contract(NODE_SIGNAL_SPST_A)->safe_level);
    assert(!find_signal_contract(NODE_SIGNAL_SPST_B)->safe_level);
    assert(en_2->active_high && !sensor_2_iso->active_high);
    assert(en_3->active_high && !sensor_3_iso->active_high);
    assert(rs485_de->active_high == rs485_re->active_high);
}

static void test_power_domain_contract(void)
{
    const stm32u073_domain_contract_t *sensor_1 =
        stm32u073_domain_contract(NODE_DOMAIN_SENSOR_1);
    const stm32u073_domain_contract_t *sensor_2 =
        stm32u073_domain_contract(NODE_DOMAIN_SENSOR_2);
    const stm32u073_domain_contract_t *sensor_3 =
        stm32u073_domain_contract(NODE_DOMAIN_SENSOR_3);

    assert(sensor_1 != NULL && sensor_1->has_power_good);
    assert(sensor_2 != NULL && sensor_2->has_power_good);
    assert(sensor_3 != NULL && sensor_3->has_power_good);
    assert(strcmp(sensor_1->enable_net, "5V_SENSOR_1_EN") == 0);
    assert(strcmp(sensor_2->enable_net, "5V_SENSOR_2_EN") == 0);
    assert(strcmp(sensor_3->enable_net, "3.3V_SENSOR_3_EN") == 0);
    assert(strcmp(sensor_1->power_good_net, "TP6_PWR_GOOD") == 0);
    assert(strcmp(sensor_2->power_good_net, "TP5_PWR_GOOD") == 0);
    assert(strcmp(sensor_3->power_good_net, "TP10_PWR_GOOD") == 0);
    assert(find_signal_contract(NODE_SIGNAL_SENSOR_3_PG)->mcu_package_pin == 2u);
    assert(sensor_1->settle_ms == 5u);
    assert(sensor_2->settle_ms == 5u);
    assert(sensor_3->settle_ms == 5u);
    assert(strcmp(sensor_1->isolation_net, "TP9_OK") == 0);
    assert(strcmp(sensor_2->isolation_net, "I2C2_SENSOR_2_BUS_EN") == 0);
    assert(strcmp(sensor_3->isolation_net, "I2C2_SENSOR_3_BUS_EN") == 0);
}

static void test_shared_alias_contract(void)
{
    const stm32u073_signal_contract_t *de =
        find_signal_contract(NODE_SIGNAL_RS485_DE);
    const stm32u073_signal_contract_t *re =
        find_signal_contract(NODE_SIGNAL_RS485_RE);
    const stm32u073_signal_contract_t *en_2 =
        find_signal_contract(NODE_SIGNAL_SENSOR_2_EN);
    const stm32u073_signal_contract_t *sensor_2_iso =
        find_signal_contract(NODE_SIGNAL_SENSOR_2_BUS_ISO);
    const stm32u073_signal_contract_t *en_3 =
        find_signal_contract(NODE_SIGNAL_SENSOR_3_EN);
    const stm32u073_signal_contract_t *sensor_3_iso =
        find_signal_contract(NODE_SIGNAL_SENSOR_3_BUS_ISO);
    assert(de != NULL && re != NULL);
    assert(de->mcu_package_pin == re->mcu_package_pin);
    assert(strcmp(de->net_name, re->net_name) == 0);
    assert(de->active_high == re->active_high);

    assert(en_2 != NULL && sensor_2_iso != NULL);
    assert(en_2->mcu_package_pin != sensor_2_iso->mcu_package_pin);
    assert(strcmp(en_2->net_name, sensor_2_iso->net_name) != 0);
    assert(en_2->active_high != sensor_2_iso->active_high);

    assert(en_3 != NULL && sensor_3_iso != NULL);
    assert(en_3->mcu_package_pin != sensor_3_iso->mcu_package_pin);
    assert(strcmp(en_3->net_name, sensor_3_iso->net_name) != 0);
    assert(en_3->active_high != sensor_3_iso->active_high);

}

static void test_standard_mode(uint32_t timing)
{
    /* 16 MHz，每微秒 16 个内核时钟。按寄存器字段核对最小计数。 */
    uint32_t prescale = (timing >> 28) + 1u;
    uint32_t scl_high = (((timing >> 8) & 255u) + 1u) * prescale;
    uint32_t scl_low = ((timing & 255u) + 1u) * prescale;
    uint32_t scl_del = (((timing >> 20) & 15u) + 1u) * prescale;
    uint32_t sda_del = ((timing >> 16) & 15u) * prescale;
    assert(scl_high >= 64u && scl_low >= 76u);
    assert(scl_high + scl_low >= 160u);
    assert(scl_del >= 20u);
    assert(sda_del == 4u);
}

int main(void)
{
    test_stm32u073_package_mapping();
    test_power_domain_contract();
    test_shared_alias_contract();
    test_standard_mode(KA_I2C1_TIMING);
    test_standard_mode(KA_I2C2_TIMING);
    return 0;
}
