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

#ifndef SEAL_QP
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

#else
#include "board_io.h"

typedef enum { FLASH_IDLE, FLASH_PROGRAMMING, FLASH_ERASING, FLASH_CHECKING } FlashPhase;
static FlashPhase phase;
static uint32_t began;
static uint16_t erase_check;

static MediaProgress flash_begin(uint32_t flags)
{
    if (__HAL_FLASH_GET_FLAG(FLASH_FLAG_BSY)) return MEDIA_FAILED;
    if (HAL_FLASH_Unlock() != HAL_OK) return MEDIA_FAILED;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_ALL_ERRORS);
    MODIFY_REG(FLASH->CR, FLASH_CR_PNB | FLASH_CR_PER | FLASH_CR_PG, flags);
    began = board_ms();
    return MEDIA_BUSY;
}

static MediaProgress flash_poll(void)
{
    if (__HAL_FLASH_GET_FLAG(FLASH_FLAG_BSY)) {
        if (board_ms() - began <= 75u) return MEDIA_BUSY;
        phase = FLASH_IDLE;
        return MEDIA_FAILED;
    }
    bool failed = (FLASH->SR & FLASH_FLAG_ALL_ERRORS) != 0u;
    CLEAR_BIT(FLASH->CR, FLASH_CR_PNB | FLASH_CR_PER | FLASH_CR_PG);
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_ALL_ERRORS);
    (void)HAL_FLASH_Lock();
    phase = FLASH_IDLE;
    return failed ? MEDIA_FAILED : MEDIA_DONE;
}

static MediaProgress flash_program_step(void *context, uint16_t offset, uint64_t bits)
{
    (void)context;
    if (phase == FLASH_PROGRAMMING) return flash_poll();
    MediaProgress result = flash_begin(FLASH_CR_PG);
    if (result == MEDIA_FAILED) return result;

    volatile uint32_t *target = (volatile uint32_t *)(JOURNAL_ADDRESS + offset);
    target[0] = (uint32_t)bits;
    __ISB();
    target[1] = (uint32_t)(bits >> 32u);
    phase = FLASH_PROGRAMMING;
    return MEDIA_BUSY;
}

static MediaProgress flash_erase_step(void *context, uint8_t page)
{
    (void)context;
    if (phase == FLASH_IDLE) {
        uint32_t flags = FLASH_CR_PER | ((uint32_t)(FIRST_DATA_PAGE + page) << FLASH_CR_PNB_Pos);
        MediaProgress result = flash_begin(flags);
        if (result == MEDIA_FAILED) return result;
        SET_BIT(FLASH->CR, FLASH_CR_STRT);
        phase = FLASH_ERASING;
        return MEDIA_BUSY;
    }
    if (phase == FLASH_ERASING) {
        MediaProgress result = flash_poll();
        if (result != MEDIA_DONE) return result;
        erase_check = 0;
        phase = FLASH_CHECKING;
    }
    const volatile uint32_t *check = (const volatile uint32_t *)(JOURNAL_ADDRESS + (uint32_t)page * FLASH_PAGE_SIZE);
    for (unsigned word = 0; word < 32u; ++word) {
        if (check[erase_check++] != UINT32_MAX) {
            phase = FLASH_IDLE;
            return MEDIA_FAILED;
        }
    }
    if (erase_check < FLASH_PAGE_SIZE / sizeof(uint32_t)) return MEDIA_BUSY;
    phase = FLASH_IDLE;
    return MEDIA_DONE;
}

JournalMedia board_journal_flash(void)
{
    return (JournalMedia){.read = flash_read, .program_step = flash_program_step, .erase_step = flash_erase_step};
}
#endif
