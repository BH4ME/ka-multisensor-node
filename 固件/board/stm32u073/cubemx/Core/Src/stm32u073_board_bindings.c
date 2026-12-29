#include "main.h"
#include "stm32u073_board_bindings.h"
#include "stm32u073_usb_cdc_debug.h"

#include <string.h>

#include "bq25798.h"
#include "stm32u073_board.h"
#include "stm32u073_lptim1_stop.h"
#include "stm32u073_schematic_contract.h"
#include "stm32u073_storage.h"

static stm32u073_lptim1_stop_t g_lptim1_stop;
static volatile bool g_usb_vbus_falling;

static stm32u073_pin_t output_pin(GPIO_TypeDef *port,
                                  uint16_t pin,
                                  bool active_high)
{
    stm32u073_pin_t result = {
        .port = port,
        .pin = pin,
        .valid = true,
        .active_high = active_high,
        .restore_valid = false,
        .restore_mode = 0u,
        .restore_pull = 0u,
        .restore_speed = 0u,
        .restore_alternate = 0u,
    };
    return result;
}

static stm32u073_pin_t input_pin(GPIO_TypeDef *port,
                                 uint16_t pin,
                                 bool active_high)
{
    return output_pin(port, pin, active_high);
}

static void configure_i2c2_bus_gpio(void)
{
    GPIO_InitTypeDef init = {0};
    init.Pin = GPIO_PIN_10 | GPIO_PIN_11;
    init.Mode = GPIO_MODE_OUTPUT_OD;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    init.Alternate = 0u;
    HAL_GPIO_Init(GPIOB, &init);
}

static void configure_i2c2_peripheral_pins(void)
{
    GPIO_InitTypeDef init = {0};
    init.Pin = GPIO_PIN_10 | GPIO_PIN_11;
    init.Mode = GPIO_MODE_AF_OD;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    init.Alternate = GPIO_AF4_I2C2;
    HAL_GPIO_Init(GPIOB, &init);
}

static bool domain_rail_is_asserted(node_power_domain_t domain)
{
    switch (domain) {
    case NODE_DOMAIN_SENSOR_1:
        return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_SET ||
               HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2) == GPIO_PIN_SET;
    case NODE_DOMAIN_SENSOR_2:
        return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_SET ||
               HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET;
    case NODE_DOMAIN_SENSOR_3:
        return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_SET;
    default:
        return false;
    }
}

static bool system_power_present(void *ctx)
{
    stm32u073_board_t *board = (stm32u073_board_t *)ctx;
    if (board == NULL || board->i2c[NODE_I2C_1] == NULL) {
        return false;
    }
    uint32_t timeout = board->hal_timeout_ms == 0u
                           ? 100u
                           : board->hal_timeout_ms;
    return HAL_I2C_IsDeviceReady(
               board->i2c[NODE_I2C_1],
               (uint16_t)BQ25798_I2C_ADDRESS << 1,
               2u,
               timeout) == HAL_OK;
}

static bool recover_i2c2_bus(bool require_released)
{
    if (hi2c2.Instance != I2C2 || HAL_I2C_DeInit(&hi2c2) != HAL_OK) {
        return false;
    }

    /* Reset the peripheral state before touching a switched sensor bus. */
    configure_i2c2_bus_gpio();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_PIN_SET);
    HAL_Delay(1u);

    bool bus_released =
        HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET &&
        HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_SET;
    for (uint8_t pulse = 0u; pulse < 9u && !bus_released; ++pulse) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
        HAL_Delay(1u);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
        HAL_Delay(1u);
        bus_released =
            HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET &&
            HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_SET;
    }

    if (bus_released) {
        /* A STOP condition leaves both lines released before reinitializing. */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
        HAL_Delay(1u);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
        HAL_Delay(1u);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
        HAL_Delay(1u);
        bus_released =
            HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET &&
            HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_SET;
    }

    configure_i2c2_peripheral_pins();
    MX_I2C2_Init();
    return !require_released || bus_released;
}

static bool disable_domain_drivers(void *ctx, node_power_domain_t domain)
{
    (void)ctx;
    switch (domain) {
    case NODE_DOMAIN_SENSOR_1:
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
        return HAL_UART_Abort(&huart3) == HAL_OK;
    case NODE_DOMAIN_SENSOR_2:
        if (HAL_UART_Abort(&huart4) != HAL_OK) {
            return false;
        }
        return recover_i2c2_bus(domain_rail_is_asserted(domain));
    case NODE_DOMAIN_SENSOR_3:
        return recover_i2c2_bus(domain_rail_is_asserted(domain));
    default:
        return false;
    }
}

static int humidity_unavailable(void *ctx, int32_t *humidity_centi_pct)
{
    (void)ctx;
    if (humidity_centi_pct != NULL) {
        *humidity_centi_pct = -1;
    }
    return -1;
}

bool stm32u073_generated_usb_vbus_present(void)
{
    return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_RESET;
}

void HAL_GPIO_EXTI_Falling_Callback(uint16_t pin)
{
    if (pin == GPIO_PIN_0) {
        g_usb_vbus_falling = true;
    }
}

static uint8_t read_stop_wake_sources(void *ctx)
{
    stm32u073_lptim1_stop_t *stop = (stm32u073_lptim1_stop_t *)ctx;
    uint8_t sources = 0u;
    if (stm32u073_generated_usb_vbus_present() || g_usb_vbus_falling ||
        __HAL_GPIO_EXTI_GET_FALLING_IT(GPIO_PIN_0) != 0u) {
        sources |= STM32U073_STOP_WAKE_USB;
    }
    g_usb_vbus_falling = false;
    if (stm32u073_lptim1_stop_wake_pending(stop)) {
        sources |= STM32U073_STOP_WAKE_LPTIM;
    }
    return sources;
}

static bool resume_after_stop(void *ctx)
{
    (void)ctx;
    stm32u073_init_bus_peripherals();
    MX_USB_PCD_Init();
    return true;
}

void stm32u073_generated_lptim1_irq(void)
{
    stm32u073_lptim1_stop_irq_handler(&g_lptim1_stop);
}

void stm32u073_board_bind_generated_handles(stm32u073_board_t *board)
{
    if (board == NULL) {
        return;
    }

    memset(board, 0, sizeof(*board));
    board->hal_timeout_ms = 100u;
    rak3172_lorawan_config_t rak3172_config;
    rak3172_lorawan_config_set_defaults(&rak3172_config);
    rak3172_lorawan_config_set_cn470(&rak3172_config);
    stm32u073_board_enable_rak3172(board, &rak3172_config);

    board->i2c[NODE_I2C_1] = &hi2c1;
    board->i2c[NODE_I2C_2] = &hi2c2;
    board->spi[NODE_SPI_1] = &hspi1;
    board->uart[NODE_UART_RAK3172] = &huart2;
    board->uart[NODE_UART_WS302] = &huart3;
    board->uart[NODE_UART_SENSOR_2] = &huart4;
    board->uart[NODE_UART_DEBUG] = &huart1;
    board->debug_uart = &huart1;

    /* PB14 仅使能 U47、U41。U9 的三个串口开关由 TP9_OK 自动接通。 */
    board->signal[NODE_SIGNAL_SENSOR_2_EN] =
        output_pin(GPIOB, GPIO_PIN_12, true);
    board->signal[NODE_SIGNAL_SENSOR_3_EN] =
        output_pin(GPIOB, GPIO_PIN_13, true);
    board->signal[NODE_SIGNAL_SENSOR_1_EN] =
        output_pin(GPIOB, GPIO_PIN_14, true);
    board->signal[NODE_SIGNAL_SPST_4_INH] =
        output_pin(GPIOB, GPIO_PIN_15, true);
    board->signal[NODE_SIGNAL_SPST_A] =
        output_pin(GPIOA, GPIO_PIN_15, true);
    board->signal[NODE_SIGNAL_SPST_B] =
        output_pin(GPIOA, GPIO_PIN_8, true);
    board->signal[NODE_SIGNAL_RS485_DE] =
        output_pin(GPIOB, GPIO_PIN_1, true);
    board->signal[NODE_SIGNAL_RS485_RE] =
        output_pin(GPIOB, GPIO_PIN_1, true);
    /* ISO 是隔离请求。写 true 时输出低，断开 U12 对应的 SDA 和 SCL。 */
    board->signal[NODE_SIGNAL_SENSOR_2_BUS_ISO] =
        output_pin(GPIOF, GPIO_PIN_0, false);
    board->signal[NODE_SIGNAL_SENSOR_3_BUS_ISO] =
        output_pin(GPIOF, GPIO_PIN_1, false);
    /* PB2 保留 TP6_PWR_GOOD 网名。只有 TP6_OK 和 TP9_OK 都高才有效。 */
    board->signal[NODE_SIGNAL_SENSOR_1_PG] =
        input_pin(GPIOB, GPIO_PIN_2, true);
    board->signal[NODE_SIGNAL_SENSOR_2_PG] =
        input_pin(GPIOB, GPIO_PIN_3, true);
    board->signal[NODE_SIGNAL_SENSOR_3_PG] =
        input_pin(GPIOC, GPIO_PIN_13, true);
    board->signal[NODE_SIGNAL_PMIC_CE] =
        output_pin(GPIOA, GPIO_PIN_10, false);
    board->signal[NODE_SIGNAL_PMIC_INT] =
        input_pin(GPIOB, GPIO_PIN_4, true);
    board->signal[NODE_SIGNAL_BMP585_INT] =
        input_pin(GPIOB, GPIO_PIN_5, true);
    board->domain_fully_isolated[NODE_DOMAIN_SENSOR_1] = true;
    board->domain_fully_isolated[NODE_DOMAIN_SENSOR_2] = true;
    board->domain_fully_isolated[NODE_DOMAIN_SENSOR_3] = true;

    board->nor_cs_valid = true;
    board->nor_cs_port = GPIOA;
    board->nor_cs_pin = GPIO_PIN_4;

    board->internal_flash_base = STM32U073_INTERNAL_LOG_BASE;
    board->internal_flash_page_size = STM32U073_FLASH_PAGE_BYTES;
    board->internal_flash_capacity = STM32U073_INTERNAL_LOG_BYTES;
    board->system_core_clock_hz = SystemCoreClock;

    board->peripheral_ctx = board;
    board->callback_ctx = &g_lptim1_stop;
    board->disable_domain_drivers = disable_domain_drivers;
    /*
     * BMP585 and the optional SHT40 are owned by node_app. The authoritative
     * schematic does not confirm an SHT40 attachment, so node_app probes
     * address 0x44 and keeps humidity fail-closed when it does not answer.
     * BQ25798 voltage/current ADC ownership also stays in node_app after its
     * verified PMIC configuration; it is not duplicated in this binding.
     */
    board->read_environment = NULL;
    board->read_humidity = humidity_unavailable;
    board->read_battery = NULL;
    board->system_power_present = system_power_present;
    stm32u073_bind_storage(board);

    static const stm32u073_lptim1_stop_config_t lptim1_config = {
        .rcc_clock_source = RCC_LPTIM1CLKSOURCE_LSI,
        .clock_hz = LSI_VALUE,
        .lptim_sleep_clock_enabled = true,
        .irq_enabled = true,
        .irq_number = TIM6_DAC_LPTIM1_IRQn,
        .write_timeout_ms = 10u,
    };
    if (stm32u073_lptim1_stop_init(
            &g_lptim1_stop, &hlptim1, &lptim1_config) == NODE_OK &&
        stm32u073_lptim1_stop_start(&g_lptim1_stop) == NODE_OK) {
        board->millis_source = stm32u073_lptim1_stop_millis;
        board->arm_stop_wakeup = stm32u073_lptim1_stop_arm_wakeup;
        board->read_stop_wake_sources = read_stop_wake_sources;
        board->finish_stop_wakeup = stm32u073_lptim1_stop_disarm;
        board->resume_after_stop = resume_after_stop;
    }
}
