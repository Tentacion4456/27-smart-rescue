/**
 * @file    servo.c
 * @brief   舵机 / 爪子软件 PWM 实现（从 main.c 逐字搬移）
 */
#include "Driver/servo.h"
#include "Bsp/bsp.h"        /* htim5：SwServo_Init 里要停掉其硬件通道 */

/* 同时置位/复位 8 个软件 PWM 引脚 */
static void SwServo_Write(uint8_t high)
{
    if (high)
    {
        GPIOA->BSRR = SWP_A;
        GPIOB->BSRR = SWP_B;
        GPIOG->BSRR = SWP_G;
    }
    else
    {
        GPIOA->BSRR = (uint32_t)SWP_A << 16;
        GPIOB->BSRR = (uint32_t)SWP_B << 16;
        GPIOG->BSRR = (uint32_t)SWP_G << 16;
    }
}

/* DWT 周期计数器实现的微秒延时：tick 数按 SystemCoreClock 自动换算，
 * 与主频无关（当前 64MHz 下 1us = 64 个周期）。 */
static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000u);
    uint32_t guard = 0;

    /* DWT 万一没计数，guard 到上限强制退出，避免死等 */
    while (((DWT->CYCCNT - start) < ticks) && (++guard < (ticks * 4u)))
    {
    }
}

/* 以固定脉宽持续输出 ms 毫秒（20ms 周期 = 50Hz） */
static void Servo_Run(uint16_t pulse_us, uint32_t ms)
{
    uint32_t start = HAL_GetTick();

    while ((HAL_GetTick() - start) < ms)
    {
        SwServo_Write(1);
        delay_us(pulse_us);
        SwServo_Write(0);
        delay_us(20000u - pulse_us);
    }
}

void SwServo_EnableDWT(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    *(volatile uint32_t *)0xE0001FB0u = 0xC5ACCE55u;   /* DWT LAR 解锁 */
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void SwServo_Init(void)
{
    GPIO_InitTypeDef g = {0};

    (void)HAL_TIM_PWM_Stop(&htim5, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Stop(&htim5, TIM_CHANNEL_4);

    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    g.Pin = SWP_A; HAL_GPIO_Init(GPIOA, &g);
    g.Pin = SWP_B; HAL_GPIO_Init(GPIOB, &g);
    g.Pin = SWP_G; HAL_GPIO_Init(GPIOG, &g);

    GPIOA->BSRR = (uint32_t)SWP_A << 16;
    GPIOB->BSRR = (uint32_t)SWP_B << 16;
    GPIOG->BSRR = (uint32_t)SWP_G << 16;
}

/* 爪子张开：正转较长时间（开爪行程长） */
void Claw_Open(void)
{
    Servo_Run(CLAW_OPEN_US, CLAW_OPEN_MS);
    Servo_Run(CLAW_STOP_US, 50u);       /* 补一小段停转脉宽，让舵机收住 */
}

/* 爪子闭合：反转较短时间（闭爪行程短） */
void Claw_Close(void)
{
    Servo_Run(CLAW_CLOSE_US, CLAW_CLOSE_MS);
    Servo_Run(CLAW_STOP_US, 50u);
}

void Servo_SetPulse(uint16_t us)
{
    if (us < 500u)
    {
        us = 500u;
    }
    if (us > 2500u)
    {
        us = 2500u;
    }
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, us);
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, us);   /* PA3 备用输出 */
}
