#ifndef STM32U073_SCHEMATIC_CONTRACT_H
#define STM32U073_SCHEMATIC_CONTRACT_H

/*
 * Schematic-level contract for the STM32U073 board adapter.
 *
 * This file deliberately contains logical net names and sequencing
 * expectations, not guessed MCU ports or pins. The generated CubeMX project
 * binds the logical signals to GPIO_TypeDef/UART/I2C/SPI handles.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hal_port.h"

/* I2C 内核 16 MHz。预分频 4，高 20 拍、低 22 拍，SCLDEL 6 拍。 */
#define KA_I2C1_TIMING 0x30511315u
#define KA_I2C2_TIMING 0x30511315u

/*
 * U26 is STM32U073CBT6. The "B" Flash-density code provides 128 KiB of
 * internal Flash with 2 KiB pages. Reserve the final 16 KiB for the
 * wear-leveled telemetry log; the application linker script must keep this
 * region free.
 */
#define STM32U073_FLASH_BASE_ADDRESS 0x08000000u
#define STM32U073_FLASH_CAPACITY_BYTES (128u * 1024u)
#define STM32U073_FLASH_PAGE_BYTES 2048u
#define STM32U073_INTERNAL_LOG_BYTES (16u * 1024u)
#define STM32U073_INTERNAL_LOG_BASE \
    (STM32U073_FLASH_BASE_ADDRESS + STM32U073_FLASH_CAPACITY_BYTES - \
     STM32U073_INTERNAL_LOG_BYTES)

typedef enum {
    STM32U073_SIGNAL_OUTPUT = 0,
    STM32U073_SIGNAL_INPUT,
    STM32U073_SIGNAL_BIDIRECTIONAL
} stm32u073_signal_direction_t;

typedef struct {
    node_signal_t signal;
    const char *net_name;
    const char *purpose;
    uint8_t mcu_package_pin;
    stm32u073_signal_direction_t direction;
    bool safe_level;
    bool active_high;
} stm32u073_signal_contract_t;

typedef struct {
    node_power_domain_t domain;
    const char *power_net;
    const char *enable_net;
    const char *power_good_net;
    const char *isolation_net;
    uint32_t settle_ms;
    bool has_power_good;
} stm32u073_domain_contract_t;

typedef struct {
    const char *logical_name;
    const char *cube_pin_name;
    const char *signal;
    const char *net_name;
    uint8_t mcu_package_pin;
} stm32u073_usb_pin_contract_t;

/*
 * CubeMX labels these package pins as "PA11 [PA9]" and "PA12 [PA10]" on
 * STM32U0 alternate pinout views. The physical USB FS signals remain PA11
 * D- and PA12 D+. PA9 is USART1 debug TX and PA10 is CHG_ENABLE.
 */
static const stm32u073_usb_pin_contract_t STM32U073_USB_PIN_CONTRACTS[] = {
    {"USB_DM", "PA11 [PA9]", "USB_DM", "USB_1_N", 32u},
    {"USB_DP", "PA12 [PA10]", "USB_DP", "USB_1_P", 33u},
};

static const stm32u073_signal_contract_t STM32U073_SIGNAL_CONTRACTS[] = {
    {NODE_SIGNAL_SENSOR_2_EN, "5V_SENSOR_2_EN", "PB12 to U53 EN",
     25u, STM32U073_SIGNAL_OUTPUT, false, true},
    {NODE_SIGNAL_SENSOR_3_EN, "3.3V_SENSOR_3_EN", "PB13 to U42 EN",
     26u, STM32U073_SIGNAL_OUTPUT, false, true},
    {NODE_SIGNAL_SENSOR_1_EN, "5V_SENSOR_1_EN", "PB14 to U47 and U41 EN",
     27u, STM32U073_SIGNAL_OUTPUT, false, true},
    {NODE_SIGNAL_SPST_4_INH, "SPST_4_INH", "U15 UART inhibit",
     28u, STM32U073_SIGNAL_OUTPUT, true, true},
    {NODE_SIGNAL_SPST_A, "SPST_A", "U15 channel select A",
     38u, STM32U073_SIGNAL_OUTPUT, false, true},
    {NODE_SIGNAL_SPST_B, "SPST_B", "U15 channel select B",
     29u, STM32U073_SIGNAL_OUTPUT, false, true},
    {NODE_SIGNAL_RS485_DE, "USART3_RTS_DE",
     "THVD1450 DE and /RE shared control through U9",
     19u, STM32U073_SIGNAL_OUTPUT, false, true},
    {NODE_SIGNAL_RS485_RE, "USART3_RTS_DE",
     "Logical /RE alias of the shared DE control net",
     19u, STM32U073_SIGNAL_OUTPUT, false, true},
    {NODE_SIGNAL_SENSOR_2_BUS_ISO, "I2C2_SENSOR_2_BUS_EN",
     "PF0: U12 SPS30 pair",
     5u, STM32U073_SIGNAL_OUTPUT, true, false},
    {NODE_SIGNAL_SENSOR_3_BUS_ISO, "I2C2_SENSOR_3_BUS_EN",
     "PF1: U12 SDP33 pair",
     6u, STM32U073_SIGNAL_OUTPUT, true, false},
    {NODE_SIGNAL_SENSOR_1_PG, "TP6_PWR_GOOD", "PB2: TP6_OK AND TP9_OK",
     20u, STM32U073_SIGNAL_INPUT, false, true},
    {NODE_SIGNAL_SENSOR_2_PG, "TP5_PWR_GOOD", "Sensor 2 load power-good",
     39u, STM32U073_SIGNAL_INPUT, false, true},
    {NODE_SIGNAL_SENSOR_3_PG, "TP10_PWR_GOOD", "Sensor 3 load power-good",
     2u, STM32U073_SIGNAL_INPUT, false, true},
    {NODE_SIGNAL_PMIC_CE, "CHG_ENABLE",
     "PA10: Physical charge request held low for bring-up",
     31u, STM32U073_SIGNAL_OUTPUT, true, false},
    {NODE_SIGNAL_PMIC_INT, "PMIC_INT", "BQ25798 interrupt",
     40u, STM32U073_SIGNAL_INPUT, false, true},
    {NODE_SIGNAL_BMP585_INT, "BMP585_INT", "BMP585 interrupt",
     41u, STM32U073_SIGNAL_INPUT, false, true},
};

static const stm32u073_domain_contract_t STM32U073_DOMAIN_CONTRACTS[] = {
    {NODE_DOMAIN_SENSOR_1, "5V_SENSOR_1", "5V_SENSOR_1_EN",
     "TP6_PWR_GOOD", "TP9_OK", 5u, true},
    {NODE_DOMAIN_SENSOR_2, "5V_SENSOR_2", "5V_SENSOR_2_EN",
     "TP5_PWR_GOOD", "I2C2_SENSOR_2_BUS_EN", 5u, true},
    {NODE_DOMAIN_SENSOR_3, "3.3V_SENSOR_3", "3.3V_SENSOR_3_EN",
     "TP10_PWR_GOOD", "I2C2_SENSOR_3_BUS_EN", 5u, true},
};

static inline const stm32u073_signal_contract_t *
stm32u073_signal_contract(node_signal_t signal)
{
    for (size_t index = 0u;
         index < sizeof(STM32U073_SIGNAL_CONTRACTS) /
                     sizeof(STM32U073_SIGNAL_CONTRACTS[0]);
         ++index) {
        if (STM32U073_SIGNAL_CONTRACTS[index].signal == signal) {
            return &STM32U073_SIGNAL_CONTRACTS[index];
        }
    }
    return NULL;
}

static inline const stm32u073_domain_contract_t *
stm32u073_domain_contract(node_power_domain_t domain)
{
    for (size_t index = 0u;
         index < sizeof(STM32U073_DOMAIN_CONTRACTS) /
                     sizeof(STM32U073_DOMAIN_CONTRACTS[0]);
         ++index) {
        if (STM32U073_DOMAIN_CONTRACTS[index].domain == domain) {
            return &STM32U073_DOMAIN_CONTRACTS[index];
        }
    }
    return NULL;
}

#endif
