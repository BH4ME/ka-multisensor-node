#ifndef STM32U073_USB_CDC_DEBUG_H
#define STM32U073_USB_CDC_DEBUG_H

#include <stddef.h>
#include <stdint.h>

#include "stm32u0xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

int stm32u073_usb_cdc_debug_init(PCD_HandleTypeDef *pcd);
int stm32u073_usb_cdc_disconnect(void);
int stm32u073_usb_cdc_is_configured(void);
int stm32u073_usb_cdc_write(const uint8_t *data, size_t length,
                            uint32_t timeout_ms);
int stm32u073_usb_cdc_read(uint8_t *data, size_t capacity, size_t *length);
int stm32u073_usb_cdc_printf(const char *format, ...);
void stm32u073_usb_cdc_poll(void);
void stm32u073_usb_cdc_trace_irq_snapshot(uint32_t istr_before,
                                          uint32_t istr_after);

#ifdef __cplusplus
}
#endif

#endif
