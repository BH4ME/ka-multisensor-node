#include "main.h"
#include "stm32u073_schematic_contract.h"

#define USB_CDC_EP0_OUT_PMA 0x20u
#define USB_CDC_EP0_IN_PMA 0x60u
#define USB_CDC_CMD_IN_PMA 0xA0u
#define USB_CDC_OUT_PMA 0xC0u
#define USB_CDC_IN_PMA 0x100u

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;
SPI_HandleTypeDef hspi1;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart4;
LPTIM_HandleTypeDef hlptim1;
PCD_HandleTypeDef hpcd_USB_DRD_FS;

void stm32u073_init_bus_peripherals(void)
{
    MX_I2C1_Init();
    MX_I2C2_Init();
    MX_SPI1_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    MX_USART3_UART_Init();
    MX_UART4_Init();
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    RCC_PeriphCLKInitTypeDef periph = {0};

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI |
                         RCC_OSCILLATORTYPE_HSI48 |
                         RCC_OSCILLATORTYPE_LSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.HSI48State = RCC_HSI48_ON;
    osc.LSIState = RCC_LSI_ON;
    osc.PLL.PLLState = RCC_PLL_NONE;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                    RCC_CLOCKTYPE_PCLK1;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0) != HAL_OK) {
        Error_Handler();
    }
    __HAL_RCC_WAKEUPSTOP_CLK_CONFIG(RCC_STOP_WAKEUPCLOCK_HSI);

    periph.PeriphClockSelection =
        RCC_PERIPHCLK_USB | RCC_PERIPHCLK_LPTIM1;
    periph.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;
    periph.Lptim1ClockSelection = RCC_LPTIM1CLKSOURCE_LSI;
    if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) {
        Error_Handler();
    }

    /* The USB host's 1 kHz SOF trims the internal 48 MHz oscillator. */
    static const RCC_CRSInitTypeDef crs = {
        .Prescaler = RCC_CRS_SYNC_DIV1,
        .Source = RCC_CRS_SYNC_SOURCE_USB,
        .Polarity = RCC_CRS_SYNC_POLARITY_RISING,
        .ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000u, 1000u),
        .ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT,
        .HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT,
    };
    __HAL_RCC_CRS_CLK_ENABLE();
    HAL_RCCEx_CRSConfig(&crs);
}

void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef init = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();

    /* U9 由 TP9 供电。先禁止发送，PB8/PB9 保持无上下拉高阻。 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
    init.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    init.Mode = GPIO_MODE_ANALOG;
    init.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &init);

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8 | GPIO_PIN_10 | GPIO_PIN_15, GPIO_PIN_RESET);
    init.Pin = GPIO_PIN_4 | GPIO_PIN_8 | GPIO_PIN_10 | GPIO_PIN_15;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &init);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1 | GPIO_PIN_12 | GPIO_PIN_13 |
                               GPIO_PIN_14, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);
    init.Pin = GPIO_PIN_1 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 |
               GPIO_PIN_15;
    HAL_GPIO_Init(GPIOB, &init);

    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
    init.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOF, &init);

    init.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    init.Mode = GPIO_MODE_AF_OD;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    init.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &init);

    init.Pin = GPIO_PIN_10 | GPIO_PIN_11;
    init.Alternate = GPIO_AF4_I2C2;
    HAL_GPIO_Init(GPIOB, &init);

    init.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    init.Mode = GPIO_MODE_AF_PP;
    init.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &init);

    init.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    init.Alternate = GPIO_AF8_USART4;
    HAL_GPIO_Init(GPIOA, &init);

    init.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    init.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &init);

    init.Pin = GPIO_PIN_9;
    init.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &init);

    init.Pin = GPIO_PIN_11 | GPIO_PIN_12;
    init.Alternate = GPIO_AF10_USB;
    HAL_GPIO_Init(GPIOA, &init);

    init.Pin = GPIO_PIN_0;
    init.Mode = GPIO_MODE_IT_FALLING;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    init.Alternate = 0u;
    HAL_GPIO_Init(GPIOB, &init);
    HAL_NVIC_SetPriority(EXTI0_1_IRQn, 1u, 0u);
    HAL_NVIC_EnableIRQ(EXTI0_1_IRQn);

    init.Pin = GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
    init.Mode = GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOB, &init);

    init.Pin = GPIO_PIN_13;
    HAL_GPIO_Init(GPIOC, &init);
}

static void init_i2c(I2C_HandleTypeDef *i2c, I2C_TypeDef *instance)
{
    i2c->Instance = instance;
    i2c->Init.Timing = instance == I2C1 ? KA_I2C1_TIMING : KA_I2C2_TIMING;
    i2c->Init.OwnAddress1 = 0u;
    i2c->Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    i2c->Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    i2c->Init.OwnAddress2 = 0u;
    i2c->Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    i2c->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    i2c->Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(i2c) != HAL_OK) {
        Error_Handler();
    }
}

void MX_I2C1_Init(void)
{
    init_i2c(&hi2c1, I2C1);
}

void MX_I2C2_Init(void)
{
    init_i2c(&hi2c2, I2C2);
}

void MX_SPI1_Init(void)
{
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 7u;
    hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
    hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        Error_Handler();
    }
}

static void init_uart_common(UART_HandleTypeDef *uart,
                             USART_TypeDef *instance,
                             uint32_t baud,
                             uint32_t word_length,
                             uint32_t parity)
{
    uart->Instance = instance;
    uart->Init.BaudRate = baud;
    uart->Init.WordLength = word_length;
    uart->Init.StopBits = UART_STOPBITS_1;
    uart->Init.Parity = parity;
    uart->Init.Mode = (instance == USART1) ? UART_MODE_TX : UART_MODE_TX_RX;
    uart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart->Init.OverSampling = UART_OVERSAMPLING_16;
    uart->Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    uart->Init.ClockPrescaler = UART_PRESCALER_DIV1;
    uart->AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(uart) != HAL_OK) {
        Error_Handler();
    }
}

void MX_USART1_UART_Init(void)
{
    init_uart_common(&huart1, USART1, 115200u, UART_WORDLENGTH_8B,
                     UART_PARITY_NONE);
}

void MX_USART2_UART_Init(void)
{
    init_uart_common(&huart2, USART2, 115200u, UART_WORDLENGTH_8B,
                     UART_PARITY_NONE);
}

void MX_USART3_UART_Init(void)
{
    init_uart_common(&huart3, USART3, 9600u, UART_WORDLENGTH_9B,
                     UART_PARITY_EVEN);
}

void MX_UART4_Init(void)
{
    init_uart_common(&huart4, USART4, 9600u, UART_WORDLENGTH_8B,
                     UART_PARITY_NONE);
}

void MX_LPTIM1_Init(void)
{
    hlptim1.Instance = LPTIM1;
    hlptim1.Init.Clock.Source = LPTIM_CLOCKSOURCE_APBCLOCK_LPOSC;
    hlptim1.Init.Clock.Prescaler = LPTIM_PRESCALER_DIV32;
    hlptim1.Init.UltraLowPowerClock.Polarity = LPTIM_CLOCKPOLARITY_RISING;
    hlptim1.Init.UltraLowPowerClock.SampleTime =
        LPTIM_CLOCKSAMPLETIME_DIRECTTRANSITION;
    hlptim1.Init.Trigger.Source = LPTIM_TRIGSOURCE_SOFTWARE;
    hlptim1.Init.Trigger.ActiveEdge = LPTIM_ACTIVEEDGE_RISING;
    hlptim1.Init.Trigger.SampleTime = LPTIM_TRIGSAMPLETIME_DIRECTTRANSITION;
    hlptim1.Init.UpdateMode = LPTIM_UPDATE_IMMEDIATE;
    hlptim1.Init.CounterSource = LPTIM_COUNTERSOURCE_INTERNAL;
    hlptim1.Init.Input1Source = LPTIM_INPUT1SOURCE_GPIO;
    hlptim1.Init.Input2Source = LPTIM_INPUT2SOURCE_GPIO;
    hlptim1.Init.Period = 0xFFFFu;
    hlptim1.Init.RepetitionCounter = 0u;
    if (HAL_LPTIM_Init(&hlptim1) != HAL_OK) {
        Error_Handler();
    }
}

void MX_USB_PCD_Init(void)
{
    hpcd_USB_DRD_FS.Instance = USB_DRD_FS;
    hpcd_USB_DRD_FS.Init.dev_endpoints = 4u;
    hpcd_USB_DRD_FS.Init.speed = PCD_SPEED_FULL;
    hpcd_USB_DRD_FS.Init.ep0_mps = PCD_EP0MPS_64;
    hpcd_USB_DRD_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
    hpcd_USB_DRD_FS.Init.Sof_enable = DISABLE;
    hpcd_USB_DRD_FS.Init.low_power_enable = DISABLE;
    hpcd_USB_DRD_FS.Init.lpm_enable = DISABLE;
    hpcd_USB_DRD_FS.Init.battery_charging_enable = DISABLE;
    if (HAL_PCD_Init(&hpcd_USB_DRD_FS) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_PCDEx_PMAConfig(&hpcd_USB_DRD_FS, 0x00u, PCD_SNG_BUF,
                            USB_CDC_EP0_OUT_PMA) != HAL_OK ||
        HAL_PCDEx_PMAConfig(&hpcd_USB_DRD_FS, 0x80u, PCD_SNG_BUF,
                            USB_CDC_EP0_IN_PMA) != HAL_OK ||
        HAL_PCDEx_PMAConfig(&hpcd_USB_DRD_FS, 0x01u, PCD_SNG_BUF,
                            USB_CDC_OUT_PMA) != HAL_OK ||
        HAL_PCDEx_PMAConfig(&hpcd_USB_DRD_FS, 0x81u, PCD_SNG_BUF,
                            USB_CDC_IN_PMA) != HAL_OK ||
        HAL_PCDEx_PMAConfig(&hpcd_USB_DRD_FS, 0x82u, PCD_SNG_BUF,
                            USB_CDC_CMD_IN_PMA) != HAL_OK) {
        Error_Handler();
    }
}
