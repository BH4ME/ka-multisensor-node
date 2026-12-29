#include "main.h"

#include "stm32u073_board_bindings.h"
#include "stm32u073_node_runtime.h"
#include "stm32u073_usb_cdc_debug.h"

static stm32u073_node_runtime_t g_node_runtime;
static bool g_usb_attached;

static bool usb_cdc_update_vbus(void)
{
    const bool present = stm32u073_generated_usb_vbus_present();
    if (present && !g_usb_attached) {
        g_usb_attached = stm32u073_usb_cdc_debug_init(&hpcd_USB_DRD_FS) == 0;
    } else if (!present && g_usb_attached) {
        g_usb_attached = stm32u073_usb_cdc_disconnect() != 0;
    }
    return present || g_usb_attached;
}

static node_status_t start_node(void)
{
    if (HAL_Init() != HAL_OK) {
        Error_Handler();
    }
    SystemClock_Config();

    MX_GPIO_Init();
    stm32u073_init_bus_peripherals();
    MX_LPTIM1_Init();
    MX_USB_PCD_Init();

    (void)usb_cdc_update_vbus();
    static const uint8_t banner[] = "sensor-node board=" NODE_BOARD_VERSION " charge=disabled\r\n";
    (void)HAL_UART_Transmit(&huart1, banner, sizeof(banner) - 1u, 100u);

    return stm32u073_node_runtime_init(&g_node_runtime, NULL);
}

static node_status_t service_node_once(void)
{
    if (!usb_cdc_update_vbus()) {
        return stm32u073_node_runtime_step(&g_node_runtime);
    }

    /* Keep the processor awake to service USB while the cable is present. */
    stm32u073_usb_cdc_poll();
    node_status_t status = stm32u073_node_runtime_poll(&g_node_runtime);
    HAL_Delay(1u);
    return status;
}

static void node_fault_loop(void)
{
    for (;;) {
        HAL_Delay(1000u);
    }
}

int main(void)
{
    node_status_t status = start_node();
    if (status != NODE_OK) {
        node_fault_loop();
    }
    for (;;) {
        if (service_node_once() != NODE_OK) {
            node_fault_loop();
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart2) {
        stm32u073_rak_rx_complete(&g_node_runtime.board);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart2) {
        stm32u073_rak_rx_error(&g_node_runtime.board);
    }
}

void Error_Handler(void)
{
    __disable_irq();
    for (;;) {
        __NOP();
    }
}
