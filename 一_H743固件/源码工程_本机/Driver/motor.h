/**
 * @file    motor.h
 * @brief   四轮电机驱动（TB6612 方向脚 + PWM）
 *
 * 从 main.c 抽出。轮子编号与实车位置（2026-12-05 确认）：
 *   B = 左前(FL)   D = 右前(FR)
 *   A = 左后(RL)   C = 右后(RR)
 *
 * 正占空比下：B、D 向前；A、C 向后（电机装反）。
 * 所以逻辑「向前」时：A、C 取反，B、D 保持正（见 MOTOR_SIGN_*）。
 *
 * 注意：MOTOR_SIGN_* 不在本驱动内部使用，而是在上层混控（Track_DriveXY）
 * 把逻辑量转换成各轮实际占空比时相乘，因此这里只提供宏。
 */
#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "stm32h7xx_hal.h"

/* ---------------- 电机装反符号 ---------------- */
#define MOTOR_SIGN_A    (-1.0f)         /* 左后 RL */
#define MOTOR_SIGN_B    ( 1.0f)         /* 左前 FL */
#define MOTOR_SIGN_C    (-1.0f)         /* 右后 RR */
#define MOTOR_SIGN_D    ( 1.0f)         /* 右前 FR */

/* ---------------- 电机方向脚 ---------------- */
#define FL_IN1_PORT  GPIOB
#define FL_IN1_PIN   GPIO_PIN_0
#define FL_IN2_PORT  GPIOB
#define FL_IN2_PIN   GPIO_PIN_1

#define FR_IN1_PORT  GPIOC
#define FR_IN1_PIN   GPIO_PIN_0
#define FR_IN2_PORT  GPIOC
#define FR_IN2_PIN   GPIO_PIN_1

/* C 通道（RL）重新分配：PE0 = 方向1，PE1 = 方向2，PE5 = PWM(TIM15_CH1) */
#define RL_IN1_PORT  GPIOE
#define RL_IN1_PIN   GPIO_PIN_0
#define RL_IN2_PORT  GPIOE
#define RL_IN2_PIN   GPIO_PIN_1

/* D 通道（RR）改接到原 C 腾出的引脚 */
#define RR_IN1_PORT  GPIOC
#define RR_IN1_PIN   GPIO_PIN_4
#define RR_IN2_PORT  GPIOC
#define RR_IN2_PIN   GPIO_PIN_5

/* TB6612 总使能 */
#define STBY_PORT    GPIOF
#define STBY_PIN     GPIO_PIN_5

/**
 * @brief 设置某轮方向脚。
 * @param idx 0=FL(左前) 1=FR(右前) 2=RL(左后) 3=RR(右后)
 * @param dir >0 正转，<0 反转，0 两脚全低（滑行）
 */
void Motor_SetDir(uint8_t idx, int8_t dir);

/**
 * @brief 设置某轮占空比（带符号）。
 * @param idx 同上
 * @param duty [-1,1]；|duty| < 0.02 视为停止（方向脚清零、比较值写 0）
 */
void Motor_Set(uint8_t idx, float duty);

#endif /* __MOTOR_H__ */
