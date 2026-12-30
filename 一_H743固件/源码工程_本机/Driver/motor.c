/**
 * @file    motor.c
 * @brief   四轮电机驱动实现（从 main.c 逐字搬移）
 */
#include "Driver/motor.h"
#include "Bsp/bsp.h"        /* PWM_ARR, htim1, htim15 */

void Motor_SetDir(uint8_t idx, int8_t dir)
{
    switch (idx)
    {
    case 0:
        HAL_GPIO_WritePin(FL_IN1_PORT, FL_IN1_PIN, (dir > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(FL_IN2_PORT, FL_IN2_PIN, (dir < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        break;
    case 1:
        HAL_GPIO_WritePin(FR_IN1_PORT, FR_IN1_PIN, (dir > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(FR_IN2_PORT, FR_IN2_PIN, (dir < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        break;
    case 2:
        HAL_GPIO_WritePin(RL_IN1_PORT, RL_IN1_PIN, (dir > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(RL_IN2_PORT, RL_IN2_PIN, (dir < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        break;
    default:
        HAL_GPIO_WritePin(RR_IN1_PORT, RR_IN1_PIN, (dir > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(RR_IN2_PORT, RR_IN2_PIN, (dir < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        break;
    }
}

void Motor_Set(uint8_t idx, float duty)
{
    uint32_t ch;
    uint32_t compare;
    float mag;

    if (duty > 1.0f)
    {
        duty = 1.0f;
    }
    if (duty < -1.0f)
    {
        duty = -1.0f;
    }

    mag = (duty >= 0.0f) ? duty : -duty;

    if (mag < 0.02f)
    {
        Motor_SetDir(idx, 0);
        compare = 0u;
    }
    else
    {
        Motor_SetDir(idx, (duty > 0.0f) ? 1 : -1);
        compare = (uint32_t)(mag * (float)PWM_ARR);
    }

    switch (idx)
    {
    case 0:  ch = TIM_CHANNEL_1; break;     /* PWA = PE9  */
    case 1:  ch = TIM_CHANNEL_2; break;     /* PWB = PE11 */
    default: ch = TIM_CHANNEL_3; break;     /* PWD = PE13 */
    }

    if (idx == 2)
    {
        __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_1, compare);   /* PWC = PE5 */
    }
    else
    {
        __HAL_TIM_SET_COMPARE(&htim1, ch, compare);
    }
}
