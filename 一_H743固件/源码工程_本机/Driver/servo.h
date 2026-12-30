/**
 * @file    servo.h
 * @brief   舵机 / 爪子（软件 PWM，DWT 微秒延时）
 *
 * 本工程里能干净用作硬件 PWM 的只有 TIM5_CH3/CH4 (PA2/PA3)，
 * 其余定时器都被电机和编码器占用。软件 PWM 可以挂在任意空闲 GPIO 上，
 * 这里同时驱动 8 个常用引脚，信号线插任意一个都能出波形：
 *   PA2 PA3 PA4 PA5 PB6 PB7 PG0 PG1
 *
 * 注意：SwServo_Init() 会主动 Stop 掉 TIM5 的两个硬件通道，
 * 所以舵机/爪子实际由下面的软件 PWM 驱动。Servo_SetPulse() 仅在初始化阶段
 * 输出一次停转脉宽，其「比较值 == 微秒数」的前提在当前 64MHz 主频下不成立
 * （1 计数 = 3.125us），详见 servo.c 中的说明。
 */
#ifndef __SERVO_H__
#define __SERVO_H__

#include "stm32h7xx_hal.h"

/* ---------------- 舵机参数（SG92R 360°连续旋转） ---------------- */
#define SERVO_STOP_US   1500u           /* 1.5ms 停转；停不住可在 1470~1530 微调 */

/* ---------------- 爪子开合（与 SwServo 共用软件 PWM，信号线接 PA4） ----------------
 * 开爪行程长、动作时间长；闭爪行程短、动作时间短
 * 方向：2000us 为开，600us 为合（实车验证后修正）
 */
#define CLAW_OPEN_US    2000u           /* 开爪 */
#define CLAW_OPEN_MS    220u            /* 开爪持续时间 */
#define CLAW_CLOSE_US   600u            /* 闭爪 */
#define CLAW_CLOSE_MS   610u            /* 闭爪持续时间（原 110ms，加 0.5s 夹紧） */
#define CLAW_STOP_US    1500u           /* 停转脉宽 */

/* 软件 PWM 同时驱动的引脚组（这些引脚必须已在 BSP_GPIO_Init 中配置为输出） */
#define SWP_A   (GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5)
#define SWP_B   (GPIO_PIN_6 | GPIO_PIN_7)
#define SWP_G   (GPIO_PIN_0 | GPIO_PIN_1)

/** 使能 DWT 周期计数器，作为 delay_us 的计时基准（必须在延时类操作前调用） */
void SwServo_EnableDWT(void);

/** 把 8 个软件 PWM 引脚配成输出，并停掉 TIM5 硬件通道 */
void SwServo_Init(void);

/** 爪子张开：正转较长时间（开爪行程长） */
void Claw_Open(void);

/** 爪子闭合：反转较短时间（闭爪行程短） */
void Claw_Close(void);

/**
 * @brief 设置 TIM5 通道比较值，用作舵机高电平脉宽（500~2500us，1500us 停转）。
 *
 * 注意：脉宽 = 比较值 / 定时器计数时钟。本函数直接把 us 当比较值写入，
 * 所以「比较值 == 微秒数」只在计数时钟为 1MHz 时成立。
 * 当前主频 64MHz、TIM5 预分频 199 -> 计数时钟 320kHz -> 1 计数 = 3.125us，
 * 传入 1500 实际输出约 4.7ms，而不是 1.5ms。
 */
void Servo_SetPulse(uint16_t us);

#endif /* __SERVO_H__ */
