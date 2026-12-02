#include "journal_flash.h"
#include "main.h"
#include <string.h>

#define FIRST_DATA_PAGE 14u
#define JOURNAL_ADDRESS (FLASH_BASE + FIRST_DATA_PAGE * FLASH_PAGE_SIZE)
_Static_assert(FLASH_PAGE_SIZE == JOURNAL_PAGE_BYTES, "Journal geometry");

static void flash_read(void *context, uint16_t offset, void *data, uint16_t length)
{
    (void)context;
    memcpy(data, (const void *)(JOURNAL_ADDRESS + (uintptr_t)offset), length);
}

static bool flash_program(void *context, uint16_t offset, uint64_t bits)
{
    (void)context;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    HAL_StatusTypeDef result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, JOURNAL_ADDRESS + offset, bits);
    (void)HAL_FLASH_Lock();
    return result == HAL_OK;
}

static bool flash_erase(void *context, uint8_t page)
{
    (void)context;
    FLASH_EraseInitTypeDef request = {
        .TypeErase = FLASH_TYPEERASE_PAGES, .Page = FIRST_DATA_PAGE + page, .NbPages = 1u
    };
    uint32_t failed;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    HAL_StatusTypeDef result = HAL_FLASHEx_Erase(&request, &failed);
    (void)HAL_FLASH_Lock();
    if (result != HAL_OK) return false;
    const volatile uint32_t *check = (const volatile uint32_t *)(JOURNAL_ADDRESS + (uint32_t)page * FLASH_PAGE_SIZE);
    for (unsigned i = 0; i < FLASH_PAGE_SIZE / sizeof(uint32_t); ++i) {
        if (check[i] != UINT32_MAX) return false;
    }
    return true;
}

JournalMedia board_journal_flash(void)
{
    return (JournalMedia){.read = flash_read, .program = flash_program, .erase = flash_erase};
}
