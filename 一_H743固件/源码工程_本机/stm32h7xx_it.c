/**
 * @file    stm32h7xx_it.c
 * @brief   中断向量实现（本 demo 只用到 SysTick）
 */
#include "stm32h7xx_hal.h"

void NMI_Handler(void)
{
}

void HardFault_Handler(void)
{
    while (1)
    {
    }
}

void MemManage_Handler(void)
{
    while (1)
    {
    }
}

void BusFault_Handler(void)
{
    while (1)
    {
    }
}

void UsageFault_Handler(void)
{
    while (1)
    {
    }
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

/* K230 通信串口 USART3（PD8/PD9） */
extern UART_HandleTypeDef huart3;

void USART3_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart3);
}
