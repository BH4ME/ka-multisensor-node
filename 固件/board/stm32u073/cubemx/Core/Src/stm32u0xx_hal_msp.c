#include "main.h"

void HAL_MspInit(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();
}

void HAL_I2C_MspInit(I2C_HandleTypeDef *handle)
{
    if (handle == NULL) {
        return;
    }
    if (handle->Instance == I2C1) {
        __HAL_RCC_I2C1_CLK_ENABLE();
    } else if (handle->Instance == I2C2) {
        __HAL_RCC_I2C2_CLK_ENABLE();
    }
}

void HAL_SPI_MspInit(SPI_HandleTypeDef *handle)
{
    if (handle != NULL && handle->Instance == SPI1) {
        __HAL_RCC_SPI1_CLK_ENABLE();
    }
}

void HAL_UART_MspInit(UART_HandleTypeDef *handle)
{
    if (handle == NULL) {
        return;
    }
    if (handle->Instance == USART1) {
        __HAL_RCC_USART1_CLK_ENABLE();
        HAL_NVIC_SetPriority(USART1_IRQn, 1u, 0u);
        HAL_NVIC_EnableIRQ(USART1_IRQn);
    } else if (handle->Instance == USART2) {
        __HAL_RCC_USART2_CLK_ENABLE();
        HAL_NVIC_SetPriority(USART2_LPUART2_IRQn, 1u, 0u);
        HAL_NVIC_EnableIRQ(USART2_LPUART2_IRQn);
    } else if (handle->Instance == USART3) {
        __HAL_RCC_USART3_CLK_ENABLE();
    } else if (handle->Instance == USART4) {
        __HAL_RCC_USART4_CLK_ENABLE();
    }
}

void HAL_LPTIM_MspInit(LPTIM_HandleTypeDef *handle)
{
    if (handle != NULL && handle->Instance == LPTIM1) {
        __HAL_RCC_LPTIM1_CLK_ENABLE();
        __HAL_RCC_LPTIM1_CLK_SLEEP_ENABLE();
        HAL_NVIC_SetPriority(TIM6_DAC_LPTIM1_IRQn, 1u, 0u);
        HAL_NVIC_EnableIRQ(TIM6_DAC_LPTIM1_IRQn);
    }
}

void HAL_PCD_MspInit(PCD_HandleTypeDef *handle)
{
    if (handle != NULL && handle->Instance == USB_DRD_FS) {
        HAL_PWREx_EnableVddUSB();
        __HAL_RCC_USB_CLK_ENABLE();
        HAL_NVIC_SetPriority(USB_DRD_FS_IRQn, 1u, 0u);
        HAL_NVIC_EnableIRQ(USB_DRD_FS_IRQn);
    }
}

void HAL_I2C_MspDeInit(I2C_HandleTypeDef *handle)
{
    if (handle == NULL) {
        return;
    }
    if (handle->Instance == I2C1) {
        __HAL_RCC_I2C1_CLK_DISABLE();
    } else if (handle->Instance == I2C2) {
        __HAL_RCC_I2C2_CLK_DISABLE();
    }
}

void HAL_SPI_MspDeInit(SPI_HandleTypeDef *handle)
{
    if (handle != NULL && handle->Instance == SPI1) {
        __HAL_RCC_SPI1_CLK_DISABLE();
    }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef *handle)
{
    if (handle == NULL) {
        return;
    }
    if (handle->Instance == USART1) {
        HAL_NVIC_DisableIRQ(USART1_IRQn);
        __HAL_RCC_USART1_CLK_DISABLE();
    } else if (handle->Instance == USART2) {
        HAL_NVIC_DisableIRQ(USART2_LPUART2_IRQn);
        __HAL_RCC_USART2_CLK_DISABLE();
    } else if (handle->Instance == USART3) {
        __HAL_RCC_USART3_CLK_DISABLE();
    } else if (handle->Instance == USART4) {
        __HAL_RCC_USART4_CLK_DISABLE();
    }
}

void HAL_LPTIM_MspDeInit(LPTIM_HandleTypeDef *handle)
{
    if (handle != NULL && handle->Instance == LPTIM1) {
        HAL_NVIC_DisableIRQ(TIM6_DAC_LPTIM1_IRQn);
        __HAL_RCC_LPTIM1_CLK_SLEEP_DISABLE();
        __HAL_RCC_LPTIM1_CLK_DISABLE();
    }
}

void HAL_PCD_MspDeInit(PCD_HandleTypeDef *handle)
{
    if (handle != NULL && handle->Instance == USB_DRD_FS) {
        HAL_NVIC_DisableIRQ(USB_DRD_FS_IRQn);
        __HAL_RCC_USB_CLK_DISABLE();
        HAL_PWREx_DisableVddUSB();
    }
}
