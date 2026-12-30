/**
 * @file    bsp.c
 * @brief   板级初始化统一入口 + 硬件错误兜底
 */
#include "bsp.h"

/**
 * @brief 一次性完成「系统时钟 + GPIO + 三组定时器 + 四路编码器」初始化。
 *
 * 调用顺序与拆分前的 main() 完全一致，行为等价：
 *   HAL_Init()
 *   SystemClock_Config()   -> BSP_ClockConfig()
 *   MX_GPIO_Init()         -> BSP_GPIO_Init()   （内含 TIM/SPI 时钟使能，必须在前）
 *   MX_TIM1_Init()         -> BSP_TIM1_PwmInit()
 *   MX_TIM5_Init()         -> BSP_TIM5_ServoPwmInit()
 *   MX_TIM15_Init()        -> BSP_TIM15_PwmInit()
 *   MX_ENC_Init()          -> BSP_EncoderInit()
 *
 * 未包含（按原位置在 main.c 中分别调用）：
 *   USART3 -> MX_USART3_Init()    SPI2 -> BSP_SPI2_Init()
 */
void BSP_Init(void)
{
    BSP_ClockConfig();
    BSP_GPIO_Init();
    BSP_TIM1_PwmInit();
    BSP_TIM5_ServoPwmInit();
    BSP_TIM15_PwmInit();
    BSP_EncoderInit();
}

/**
 * @brief 硬件错误兜底：翻转板载蓝灯并停机。
 */
void Error_Handler(void)
{
    while (1)
    {
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        HAL_Delay(100);
    }
}
