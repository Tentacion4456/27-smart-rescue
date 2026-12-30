/**
 * @file    bsp.h
 * @brief   板级支持包（Board Support Package）公共接口
 *
 * 本模块只负责外设初始化与外设句柄，不含任何业务逻辑。
 * 从 main.c 中拆分出来的 7 个初始化函数：
 *   - 系统时钟          -> bsp_clock.c
 *   - GPIO 与引脚复用   -> bsp_gpio.c
 *   - TIM1/TIM5/TIM15   -> bsp_tim.c
 *   - 四路编码器        -> bsp_tim.c
 *   - SPI2 (BMI088)     -> bsp_spi.c
 *
 * 未拆分（仍留在 main.c）：
 *   - USART3（K230 通信）：其接收中断与帧解析共用 main.c 的 HAL_UART_RxCpltCallback
 *   - 舵机软件 PWM / 爪子：属于应用层动作，不是纯外设初始化
 */
#ifndef __BSP_H__
#define __BSP_H__

#include "stm32h7xx_hal.h"

/* ---------------- 电机 PWM 参数 ----------------
 * 注意：本板实际主频为 HSI 64MHz（PLL 关闭，见 bsp_clock.c），
 * 所以 20000 分频后 PWM 频率是 64MHz/20000 = 3.2kHz，
 * 而不是文件历史注释里写的 200MHz/20000 = 10kHz。 */
#define PWM_ARR         19999u

/* BMI088 接线方式：1 = 软件位翻转 SPI（排查用），0 = 硬件 SPI2 */
#define BMI_USE_BITBANG  0

/* 板载蓝色用户灯 */
#define LED_PORT        GPIOG
#define LED_PIN         GPIO_PIN_7

/* ---------------- 外设句柄（定义在各自的 bsp_*.c 中） ---------------- */
extern TIM_HandleTypeDef htim1;   /* 电机 PWM : TIM1_CH1/CH2/CH3 = PE9/PE11/PE13 */
extern TIM_HandleTypeDef htim2;   /* E1 编码器: PA0/PA1 (TIM2) */
extern TIM_HandleTypeDef htim3;   /* E2 编码器: PA6/PA7 (TIM3) */
extern TIM_HandleTypeDef htim4;   /* E4 编码器: PD12/PD13 (TIM4) */
extern TIM_HandleTypeDef htim5;   /* 舵机 PWM : TIM5_CH3/CH4 = PA2/PA3 */
extern TIM_HandleTypeDef htim8;   /* E3 编码器: PC6/PC7 (TIM8) */
extern TIM_HandleTypeDef htim15;  /* C 通道 PWM: TIM15_CH1 = PE5 */
extern SPI_HandleTypeDef hspi2;   /* BMI088 : SPI2 = PB13/PB14/PB15 */

/* ---------------- 初始化接口 ---------------- */
void BSP_ClockConfig(void);       /* 系统时钟：HSI 64MHz，PLL 关闭 */
void BSP_GPIO_Init(void);         /* GPIO + 外设复用 + TIM/SPI 时钟使能 */
void BSP_TIM1_PwmInit(void);      /* TIM1：电机 PWM，3 路 */
void BSP_TIM5_ServoPwmInit(void); /* TIM5：舵机 PWM（后续被软件 PWM 取代） */
void BSP_TIM15_PwmInit(void);     /* TIM15：C 通道 PWM */
void BSP_EncoderInit(void);       /* TIM2/TIM3/TIM8/TIM4：AB 相编码器 */
void BSP_SPI2_Init(void);         /* SPI2：BMI088 六轴 */

/**
 * @brief 一次性完成「时钟 + GPIO + 三组定时器 + 编码器」初始化。
 * @note  调用顺序与原 main.c 完全一致：
 *        BSP_ClockConfig -> BSP_GPIO_Init -> TIM1 -> TIM5 -> TIM15 -> 编码器。
 *        BSP_GPIO_Init 里带 TIM/SPI 时钟使能，必须先于各定时器初始化调用。
 * @note  USART3 与 SPI2 不在本函数内，需按原位置分别调用 MX_USART3_Init()
 *        与 BSP_SPI2_Init()。
 */
void BSP_Init(void);

/** 硬件错误兜底：点亮/翻转板载蓝灯并停在此处。 */
void Error_Handler(void);

#endif /* __BSP_H__ */
