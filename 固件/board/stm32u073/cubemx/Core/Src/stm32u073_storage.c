#include <string.h>

#include "main.h"
#include "mx25r6435.h"
#include "stm32u073_schematic_contract.h"
#include "stm32u073_storage.h"

#define STM32U073_INTERNAL_LOG_END \
    (STM32U073_INTERNAL_LOG_BASE + STM32U073_INTERNAL_LOG_BYTES)

enum {
    NOR_CMD_READ = 0x03u,
    NOR_CMD_READ_STATUS = 0x05u,
    NOR_CMD_WRITE_ENABLE = 0x06u,
    NOR_CMD_PAGE_PROGRAM = 0x02u,
    NOR_CMD_SECTOR_ERASE = 0x20u,
    NOR_STATUS_WIP = 1u << 0,
    NOR_STATUS_WEL = 1u << 1
};

static bool flash_range_is_valid(uint32_t address, size_t length)
{
    return length > 0u &&
           address >= STM32U073_INTERNAL_LOG_BASE &&
           address <= STM32U073_INTERNAL_LOG_END &&
           length <= (size_t)(STM32U073_INTERNAL_LOG_END - address);
}

static int flash_program(void *ctx, uint32_t address,
                         const uint8_t *data, size_t length)
{
    (void)ctx;
    if (data == NULL || !flash_range_is_valid(address, length) ||
        (address % 8u) != 0u || (length % 8u) != 0u) {
        return -1;
    }

    if (HAL_FLASH_Unlock() != HAL_OK) {
        return -1;
    }
    HAL_StatusTypeDef status = HAL_OK;
    for (size_t offset = 0u; offset < length; offset += 8u) {
        uint64_t word = 0u;
        memcpy(&word, data + offset, sizeof(word));
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                                   address + (uint32_t)offset, word);
        if (status != HAL_OK) {
            break;
        }
    }
    (void)HAL_FLASH_Lock();
    return status == HAL_OK ? 0 : -1;
}

static int flash_read(void *ctx, uint32_t address,
                      uint8_t *data, size_t length)
{
    (void)ctx;
    if (data == NULL || !flash_range_is_valid(address, length)) {
        return -1;
    }
    memcpy(data, (const void *)(uintptr_t)address, length);
    return 0;
}

static int flash_erase_page(void *ctx, uint32_t address)
{
    (void)ctx;
    if (address < STM32U073_INTERNAL_LOG_BASE ||
        address >= STM32U073_INTERNAL_LOG_END ||
        (address % STM32U073_FLASH_PAGE_BYTES) != 0u ||
        !flash_range_is_valid(address, STM32U073_FLASH_PAGE_BYTES)) {
        return -1;
    }

    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = (address - FLASH_BASE) / FLASH_PAGE_SIZE;
    erase.NbPages = 1u;
    uint32_t page_error = 0xFFFFFFFFu;
    if (HAL_FLASH_Unlock() != HAL_OK) {
        return -1;
    }
    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &page_error);
    (void)HAL_FLASH_Lock();
    return status == HAL_OK ? 0 : -1;
}

static void nor_select(bool selected)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4,
                      selected ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static HAL_StatusTypeDef nor_transfer(const uint8_t *tx,
                                      uint8_t *rx,
                                      uint16_t length)
{
    if (tx == NULL || rx == NULL || length == 0u) {
        return HAL_ERROR;
    }
    nor_select(true);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
        &hspi1, (uint8_t *)tx, rx, length, 5000u);
    nor_select(false);
    return status;
}

static int nor_read_status(uint8_t *status_register)
{
    uint8_t tx[2] = {NOR_CMD_READ_STATUS, 0u};
    uint8_t rx[2] = {0u};
    if (status_register == NULL ||
        nor_transfer(tx, rx, sizeof(tx)) != HAL_OK) {
        return -1;
    }
    *status_register = rx[1];
    return 0;
}

static int nor_wait_ready(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    for (;;) {
        uint8_t status = 0u;
        if (nor_read_status(&status) != 0) {
            return -1;
        }
        if ((status & NOR_STATUS_WIP) == 0u) {
            return 0;
        }
        if ((HAL_GetTick() - start) >= timeout_ms) {
            return -1;
        }
        HAL_Delay(1u);
    }
}

static int nor_write_enable(void)
{
    uint8_t tx[1] = {NOR_CMD_WRITE_ENABLE};
    uint8_t rx[1] = {0u};
    uint8_t status = 0u;
    if (nor_transfer(tx, rx, sizeof(tx)) != HAL_OK ||
        nor_read_status(&status) != 0 ||
        (status & NOR_STATUS_WEL) == 0u) {
        return -1;
    }
    return 0;
}

static int nor_program(void *ctx, uint32_t address,
                       const uint8_t *data, size_t length)
{
    (void)ctx;
    if (data == NULL || length == 0u ||
        address >= MX25R6435_TOTAL_BYTES ||
        length > MX25R6435_TOTAL_BYTES - address) {
        return -1;
    }

    size_t offset = 0u;
    while (offset < length) {
        uint32_t current = address + (uint32_t)offset;
        size_t chunk = length - offset;
        size_t page_remaining =
            MX25R6435_PAGE_BYTES - (current % MX25R6435_PAGE_BYTES);
        if (chunk > page_remaining) {
            chunk = page_remaining;
        }
        if (nor_write_enable() != 0) {
            return -1;
        }
        uint8_t tx[4u + MX25R6435_PAGE_BYTES] = {0u};
        uint8_t rx[sizeof(tx)] = {0u};
        tx[0] = NOR_CMD_PAGE_PROGRAM;
        tx[1] = (uint8_t)(current >> 16u);
        tx[2] = (uint8_t)(current >> 8u);
        tx[3] = (uint8_t)current;
        memcpy(&tx[4], data + offset, chunk);
        if (nor_transfer(tx, rx, (uint16_t)(4u + chunk)) != HAL_OK ||
            nor_wait_ready(MX25R6435_DEFAULT_READY_TIMEOUT_MS) != 0) {
            return -1;
        }
        offset += chunk;
    }
    return 0;
}

static int nor_read(void *ctx, uint32_t address,
                    uint8_t *data, size_t length)
{
    (void)ctx;
    if (data == NULL || length == 0u ||
        address >= MX25R6435_TOTAL_BYTES ||
        length > MX25R6435_TOTAL_BYTES - address) {
        return -1;
    }
    while (length > 0u) {
        size_t chunk = length > MX25R6435_PAGE_BYTES
                           ? MX25R6435_PAGE_BYTES
                           : length;
        uint8_t tx[4u + MX25R6435_PAGE_BYTES] = {0u};
        uint8_t rx[sizeof(tx)] = {0u};
        tx[0] = NOR_CMD_READ;
        tx[1] = (uint8_t)(address >> 16u);
        tx[2] = (uint8_t)(address >> 8u);
        tx[3] = (uint8_t)address;
        if (nor_transfer(tx, rx, (uint16_t)(4u + chunk)) != HAL_OK) {
            return -1;
        }
        memcpy(data, &rx[4], chunk);
        data += chunk;
        address += (uint32_t)chunk;
        length -= chunk;
    }
    return 0;
}

static int nor_erase_sector(void *ctx, uint32_t address)
{
    (void)ctx;
    if (address % MX25R6435_SECTOR_BYTES != 0u ||
        address >= MX25R6435_TOTAL_BYTES ||
        nor_write_enable() != 0) {
        return -1;
    }
    uint8_t tx[4] = {
        NOR_CMD_SECTOR_ERASE,
        (uint8_t)(address >> 16u),
        (uint8_t)(address >> 8u),
        (uint8_t)address
    };
    uint8_t rx[sizeof(tx)] = {0u};
    return nor_transfer(tx, rx, sizeof(tx)) == HAL_OK &&
                   nor_wait_ready(MX25R6435_DEFAULT_READY_TIMEOUT_MS) == 0
               ? 0
               : -1;
}

void stm32u073_bind_storage(stm32u073_board_t *board)
{
    board->internal_flash_program = flash_program;
    board->internal_flash_read = flash_read;
    board->internal_flash_erase_page = flash_erase_page;
    board->nor_program = nor_program;
    board->nor_read = nor_read;
    board->nor_erase_sector = nor_erase_sector;
}
