#include "main.h"
#include "stm32u0xx_it.h"

#include "stm32u073_board_bindings.h"
#include "stm32u073_usb_cdc_debug.h"

#define USB_DRD_FS_ISTR_ADDR 0x40005C44u

void NMI_Handler(void)
{
}

void HardFault_Handler(void)
{
    while (1) {
    }
}

void SVC_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void EXTI0_1_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
}

void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart1);
}

void USART2_LPUART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

void TIM6_DAC_LPTIM1_IRQHandler(void)
{
    stm32u073_generated_lptim1_irq();
}

void USB_DRD_FS_IRQHandler(void)
{
    uint32_t istr_before = *(volatile uint32_t *)USB_DRD_FS_ISTR_ADDR;
    HAL_PCD_IRQHandler(&hpcd_USB_DRD_FS);
    uint32_t istr_after = *(volatile uint32_t *)USB_DRD_FS_ISTR_ADDR;
    stm32u073_usb_cdc_trace_irq_snapshot(istr_before, istr_after);
}
