/**
 * @file    flash.c
 * @brief   通用 Flash 字编程实现（从 main.c 逐字搬移）
 */
#include "Driver/flash.h"
#include "stm32h7xx_hal.h"

uint8_t Flash_ProgramWord(uint32_t addr, const uint8_t *data)
{
    HAL_StatusTypeDef st;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);
    st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, addr, (uint32_t)(uintptr_t)data);
    HAL_FLASH_Lock();

    return (st == HAL_OK) ? 0u : 1u;
}
