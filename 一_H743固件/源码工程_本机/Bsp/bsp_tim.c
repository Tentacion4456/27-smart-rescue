/**
 * @file    bsp_tim.c
 * @brief   定时器初始化：电机 PWM(TIM1)、舵机 PWM(TIM5)、C 通道 PWM(TIM15)、四路编码器
 *
 * 从 main.c 拆分：MX_TIM1_Init / MX_TIM5_Init / MX_TIM15_Init /
 *                encoder_init / MX_ENC_Init
 *
 * 注意：本板实际主频 HSI 64MHz（PLL 关闭），因此：
 *   TIM1 / TIM15 的 PWM 频率 = 64MHz / 20000 = 3.2kHz（历史注释写的 10kHz 已过时）
 *   TIM5 舵机 PWM 频率 = 64MHz / 200 / 20000 = 16Hz（实际舵机已改用软件 PWM，
 *       见 main.c 的 SwServo_Init，会主动 Stop 掉 TIM5 的两个通道）
 */
#include "bsp.h"

/* ---------------- 外设句柄定义 ---------------- */
TIM_HandleTypeDef htim1;   /* 电机 PWM */
TIM_HandleTypeDef htim2;   /* E1 编码器: TIM2 = PA0/PA1  */
TIM_HandleTypeDef htim3;   /* E2 编码器: TIM3 = PA6/PA7  */
TIM_HandleTypeDef htim4;   /* E4 编码器: TIM4 = PD12/PD13 */
TIM_HandleTypeDef htim5;   /* 舵机 PWM: TIM5_CH3 = PA2 */
TIM_HandleTypeDef htim8;   /* E3 编码器: TIM8 = PC6/PC7  */
TIM_HandleTypeDef htim15;  /* C 通道 PWM: TIM15_CH1 = PE5 */

/**
 * @brief 电机 PWM：TIM1_CH1/CH2/CH3/CH4，10kHz 设计值（实际 3.2kHz）
 */
void BSP_TIM1_PwmInit(void)
{
    TIM_OC_InitTypeDef oc = {0};

    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = PWM_ARR;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
    {
        Error_Handler();
    }

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    (void)HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_4);

    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
}

/**
 * @brief 舵机 PWM：TIM5_CH3 / PA2，50Hz 设计值（1 计数 = 1us）
 * @note  主频 64MHz，APB1 定时器时钟 64MHz，实际约 16Hz；
 *        舵机最终由 main.c 的软件 PWM（SwServo_*）驱动，本通道会被停掉。
 */
void BSP_TIM5_ServoPwmInit(void)
{
    TIM_OC_InitTypeDef oc = {0};

    htim5.Instance = TIM5;
    htim5.Init.Prescaler = 199;             /* 64MHz / 200 = 320kHz */
    htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim5.Init.Period = 19999;              /* 320kHz / 20000 = 16Hz */
    htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim5) != HAL_OK)
    {
        Error_Handler();
    }

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 1500u;                       /* SERVO_STOP_US，上电给停转脉宽 */
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim5, &oc, TIM_CHANNEL_3) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_TIM_PWM_ConfigChannel(&htim5, &oc, TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler();
    }

    (void)HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_4);
}

/**
 * @brief C 通道 PWM：TIM15_CH1 / PE5
 */
void BSP_TIM15_PwmInit(void)
{
    TIM_OC_InitTypeDef oc = {0};

    htim15.Instance = TIM15;
    htim15.Init.Prescaler = 0;
    htim15.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim15.Init.Period = PWM_ARR;
    htim15.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim15.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_PWM_Init(&htim15) != HAL_OK)
    {
        Error_Handler();
    }

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    if (HAL_TIM_PWM_ConfigChannel(&htim15, &oc, TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }

    (void)HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_1);
}

/**
 * @brief 把一个定时器配置成 AB 相编码器模式（TI12，四倍频）
 */
static void Encoder_Init(TIM_HandleTypeDef *htim, TIM_TypeDef *inst)
{
    TIM_Encoder_InitTypeDef enc = {0};

    htim->Instance = inst;
    htim->Init.Prescaler = 0;
    htim->Init.CounterMode = TIM_COUNTERMODE_UP;
    htim->Init.Period = 0xFFFFu;            /* 16 位计数器，软件累加扩展 */
    htim->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    enc.EncoderMode = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC1Filter = 0x0F;
    enc.IC2Polarity = TIM_ICPOLARITY_RISING;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Filter = 0x0F;

    if (HAL_TIM_Encoder_Init(htim, &enc) != HAL_OK)
    {
        Error_Handler();
    }

    (void)HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL);
}

/**
 * @brief 四路编码器初始化：E1=TIM2, E2=TIM3, E3=TIM8, E4=TIM4
 */
void BSP_EncoderInit(void)
{
    Encoder_Init(&htim2, TIM2);
    Encoder_Init(&htim3, TIM3);
    Encoder_Init(&htim8, TIM8);
    Encoder_Init(&htim4, TIM4);
}
