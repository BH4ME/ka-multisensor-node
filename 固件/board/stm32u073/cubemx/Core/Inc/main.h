#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32u0xx_hal.h"

extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c2;
extern SPI_HandleTypeDef hspi1;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart4;
extern LPTIM_HandleTypeDef hlptim1;
extern PCD_HandleTypeDef hpcd_USB_DRD_FS;

void SystemClock_Config(void);
void MX_GPIO_Init(void);
void stm32u073_init_bus_peripherals(void);
void MX_I2C1_Init(void);
void MX_I2C2_Init(void);
void MX_SPI1_Init(void);
void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);
void MX_USART3_UART_Init(void);
void MX_UART4_Init(void);
void MX_LPTIM1_Init(void);
void MX_USB_PCD_Init(void);
void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif
