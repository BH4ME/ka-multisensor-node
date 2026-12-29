#ifndef STM32U0XX_HAL_H
#define STM32U0XX_HAL_H

/*
 * Small, deterministic HAL surface used only to compile and exercise the
 * real STM32U073 board adapter on the host. It is not a replacement for the
 * STM32CubeU0 HAL and must never be used for a target image.
 */

#include <stddef.h>
#include <stdint.h>

typedef enum {
    HAL_OK = 0,
    HAL_ERROR = 1,
    HAL_BUSY = 2,
    HAL_TIMEOUT = 3
} HAL_StatusTypeDef;

typedef enum {
    GPIO_PIN_RESET = 0,
    GPIO_PIN_SET = 1
} GPIO_PinState;

typedef struct {
    uint16_t pin;
    uint16_t state_mask;
    uint32_t mode;
    uint32_t pull;
    uint32_t speed;
    uint32_t alternate;
    GPIO_PinState state;
    uint32_t init_count;
} GPIO_TypeDef;

typedef struct {
    uint32_t Pin;
    uint32_t Mode;
    uint32_t Pull;
    uint32_t Speed;
    uint32_t Alternate;
} GPIO_InitTypeDef;

typedef struct {
    uint32_t BaudRate;
    uint32_t WordLength;
    uint32_t StopBits;
    uint32_t Parity;
    uint32_t Mode;
} UART_InitTypeDef;

typedef struct {
    UART_InitTypeDef Init;
    uint32_t mock_id;
    uint32_t gState;
    uint32_t RxState;
    uint16_t RxXferSize;
    uint16_t RxXferCount;
    uint32_t ErrorCode;
} UART_HandleTypeDef;

typedef struct {
    uint32_t mock_id;
} I2C_HandleTypeDef;

typedef struct {
    uint32_t mock_id;
} SPI_HandleTypeDef;

#define GPIO_MODE_ANALOG 0x01u
#define GPIO_MODE_INPUT 0x02u
#define GPIO_MODE_OUTPUT_PP 0x03u
#define GPIO_MODE_AF_PP 0x04u
#define GPIO_AF7_USART3 7u
#define GPIO_NOPULL 0x00u
#define GPIO_SPEED_FREQ_LOW 0x01u

#define UART_MODE_TX_RX 0x03u
#define UART_PARITY_NONE 0x00u
#define UART_PARITY_EVEN 0x01u
#define UART_PARITY_ODD 0x02u
#define UART_WORDLENGTH_7B 0x07u
#define UART_WORDLENGTH_8B 0x08u
#define UART_WORDLENGTH_9B 0x09u
#define UART_STOPBITS_1 0x01u
#define UART_STOPBITS_2 0x02u
#define UART_FLAG_TC 0x0040u
#define HAL_UART_STATE_READY 0x00000020u
#define HAL_UART_STATE_BUSY_TX 0x00000021u
#define HAL_UART_STATE_BUSY_RX 0x00000022u

#define PWR_STOPENTRY_WFI 0x00000000u
#define RESET 0u
#define SET 1u

extern GPIO_TypeDef mock_gpioa;
extern GPIO_TypeDef mock_gpiob;
extern GPIO_TypeDef mock_gpioc;
extern GPIO_TypeDef mock_gpiof;

#define GPIOA (&mock_gpioa)
#define GPIOB (&mock_gpiob)
#define GPIOC (&mock_gpioc)
#define GPIOF (&mock_gpiof)

#define GPIO_PIN_0 0x0001u
#define GPIO_PIN_1 0x0002u
#define GPIO_PIN_2 0x0004u
#define GPIO_PIN_3 0x0008u
#define GPIO_PIN_4 0x0010u
#define GPIO_PIN_5 0x0020u
#define GPIO_PIN_6 0x0040u
#define GPIO_PIN_7 0x0080u
#define GPIO_PIN_8 0x0100u
#define GPIO_PIN_9 0x0200u
#define GPIO_PIN_10 0x0400u
#define GPIO_PIN_11 0x0800u
#define GPIO_PIN_12 0x1000u
#define GPIO_PIN_13 0x2000u
#define GPIO_PIN_14 0x4000u
#define GPIO_PIN_15 0x8000u

typedef struct {
    HAL_StatusTypeDef gpio_write_status;
    HAL_StatusTypeDef uart_init_status;
    HAL_StatusTypeDef uart_transmit_status;
    HAL_StatusTypeDef uart_receive_status;
    HAL_StatusTypeDef i2c_status;
    HAL_StatusTypeDef spi_status;
    HAL_StatusTypeDef init_tick_status;
    uint32_t tick_ms;
    uint32_t gpio_write_count;
    uint32_t wind_uart_mode;
    uint32_t wind_uart_pull;
    uint32_t wind_uart_af_time;
    uint32_t wind_uart_af_count;
    uint32_t unsafe_wind_toggle_count;
    int drop_wind_pg_on_tx;
    int drop_wind_pg_on_rx;
    uint32_t gpio_init_count;
    uint32_t uart_init_count;
    uint32_t uart_abort_count;
    uint32_t uart_abort_transmit_count;
    uint32_t uart_transmit_count;
    uint32_t uart_receive_count;
    uint32_t uart_receive_to_idle_count;
    uint32_t uart_receive_it_count;
    uint32_t uart_transmit_it_count;
    uint32_t uart_receive_to_idle_it_count;
    uint32_t uart_irq_count;
    uint32_t uart_event_sequence;
    uint32_t uart_receive_arm_sequence;
    uint32_t uart_transmit_start_sequence;
    uint32_t i2c_probe_count;
    uint32_t i2c_transmit_count;
    uint32_t i2c_receive_count;
    uint32_t spi_transfer_count;
    uint32_t suspend_tick_count;
    uint32_t resume_tick_count;
    uint32_t stop2_count;
    uint32_t irq_mask;
    void (*on_stop2)(void);
    uint32_t delay_count;
    uint32_t last_uart_tx_length;
    uint8_t last_uart_tx[256];
    uint16_t receive_to_idle_length;
    uint32_t uart_tc_flag;
    UART_HandleTypeDef *last_uart_abort_handle;
    UART_HandleTypeDef *last_uart_abort_transmit_handle;
} stm32_hal_mock_state_t;

extern stm32_hal_mock_state_t stm32_hal_mock_state;

void stm32_hal_mock_reset(void);
uint32_t stm32_hal_mock_uart_flag(const UART_HandleTypeDef *uart,
                                  uint32_t flag);

HAL_StatusTypeDef HAL_GPIO_Init(GPIO_TypeDef *port,
                                const GPIO_InitTypeDef *init);
void HAL_GPIO_WritePin(GPIO_TypeDef *port,
                       uint16_t pin,
                       GPIO_PinState state);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *handle,
                                        uint16_t address,
                                        uint32_t trials,
                                        uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef *handle,
                                          uint16_t address,
                                          uint8_t *data,
                                          uint16_t length,
                                          uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Master_Receive(I2C_HandleTypeDef *handle,
                                         uint16_t address,
                                         uint8_t *data,
                                         uint16_t length,
                                         uint32_t timeout);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *handle,
                                          uint8_t *tx,
                                          uint8_t *rx,
                                          uint16_t length,
                                          uint32_t timeout);
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *handle,
                                    uint8_t *data,
                                    uint16_t length,
                                    uint32_t timeout);
HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *handle,
                                    uint8_t *data,
                                    uint16_t length,
                                    uint32_t timeout);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *handle,
                                      uint8_t *data,
                                      uint16_t length);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle(UART_HandleTypeDef *handle,
                                           uint8_t *data,
                                           uint16_t capacity,
                                           uint16_t *received,
                                           uint32_t timeout);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *handle,
                                       const uint8_t *data,
                                       uint16_t length);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *handle,
                                              uint8_t *data,
                                              uint16_t capacity);
void HAL_UART_IRQHandler(UART_HandleTypeDef *handle);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t delay_ms);
void HAL_SuspendTick(void);
void HAL_ResumeTick(void);
HAL_StatusTypeDef HAL_InitTick(uint32_t priority);
void HAL_PWREx_EnterSTOP2Mode(uint32_t entry);
uint32_t __get_PRIMASK(void);
void __set_PRIMASK(uint32_t mask);
void __disable_irq(void);
void __DSB(void);

#define __HAL_UART_GET_FLAG(handle, flag) \
    stm32_hal_mock_uart_flag((handle), (flag))

#endif
