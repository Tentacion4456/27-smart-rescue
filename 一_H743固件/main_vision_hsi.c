/**
 * @file    main.c
 * @brief   STM32H743ZIT6 + BMI088 陀螺仪测试（四轮停止）
 *
 * 动作：上电后四轮停止、舵机停转，初始化 SPI2 并读取 BMI088 的
 *       加速度计/陀螺仪原始数据，结果放在全局变量里可用 ST-Link 读取：
 *         bmi_status、bmi_id_acc、bmi_id_gyro、bmi_gyro_raw[3]、bmi_acc_raw[3]
 *
 * BMI088 接线：
 *   VCC → 5V     GND → GND
 *   SCK → PB13(SPI2_SCK)   SDA(MOSI) → PB15   SDO(MISO) → PB14
 *   csA → PB12（加速度计片选）  csG → PB11（陀螺仪片选）
 *   INT1~INT4 不接
 *
 * 引脚：
 *   PWM  : TIM1_CH1/CH2/CH3 = PE9 / PE11 / PE13，TIM15_CH1 = PE5
 *   舵机 : TIM5_CH3 = PA2（50Hz，脉宽 500~2500us，1500us 停转）
 *   左后(A): AIN1=PB0  AIN2=PB1   PWA=PE9
 *   左前(B): BIN1=PC0  BIN2=PC1   PWB=PE11
 *   右后(C): CIN1=PE0  CIN2=PE1   PWC=PE5(TIM15_CH1)  ← 重新分配
 *   右前(D): DIN1=PC4  DIN2=PC5   PWD=PE13
 *   STBY : PF5
 *   编码器: E1=PA0/PA1(TIM2)  E2=PA6/PA7(TIM3)  E3=PC6/PC7(TIM8)  E4=PD12/PD13(TIM4)
 *           累计计数变量 enc_total[0..3] 对应 E1..E4，可用 ST-Link 读取
 *
 * 重要：PE15 在本芯片上是 TIM1_BKIN（刹车输入），不是 TIM1_CH4，
 *       所以原来把 PWD 接到 PE15 永远不会输出 PWM，这是 D 通道不转的根因。
 *
 * 时钟：HSE 25MHz -> PLL1 400MHz，HCLK 200MHz，APB1/2 100MHz，定时器 200MHz
 *       TIM1: 200MHz / 20000 = 10kHz PWM
 */
#include "stm32h7xx_hal.h"
#include <math.h>

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;        /* E1 编码器: TIM2 = PA0/PA1  */
TIM_HandleTypeDef htim3;        /* E2 编码器: TIM3 = PA6/PA7  */
TIM_HandleTypeDef htim4;        /* E4 编码器: TIM4 = PD12/PD13 */
TIM_HandleTypeDef htim5;        /* 舵机 PWM: TIM5_CH3 = PA2 */
TIM_HandleTypeDef htim8;        /* E3 编码器: TIM8 = PC6/PC7  */
TIM_HandleTypeDef htim15;       /* C 通道 PWM: TIM15_CH1 = PE5 */
SPI_HandleTypeDef hspi2;        /* BMI088: SPI2 = PB13/PB14/PB15 */
UART_HandleTypeDef huart3;      /* K230 通信: USART3 = PD8(TX) / PD9(RX) */

/* ---------------- K230 发来的目标位置 ----------------
 * 帧格式（小端）：
 *   AA 55 | len | n | [cls xL xH yL yH] × n | xor
 *   len = 1 + 5*n，xor = len ^ n ^ 所有数据字节
 *
 * cls：目标种类 0~9（当前 8 类）
 *   0 green_cube          1 black_tetrahedron    2 orange_cuboid       3 blue_cube
 *   4 blue_safe_zone_left 5 blue_safe_zone_right 6 red_safe_zone_left  7 red_safe_zone_right
 *
 * x/y：CSI0 640x360 图像像素坐标，取检测框【底边中点】（0~999 小端 uint16）
 * H743 收到后按棋盘格标定换算成地面物理坐标：
 *   原点 = 车头中轴线与车头交点，+Y 向前，+X 向右（左为负），单位 mm
 */
#define K230_MAX_BOX    8
volatile uint8_t  k230_box_count;                  /* 最近一帧的有效目标数 */
volatile uint8_t  k230_cam;                        /* 最近一帧来自哪个摄像头：0=CSI0，1=CSI1 */
volatile uint8_t  k230_req_csi1;                   /* 1 = 请求 K230 切到 CSI1 摄像头 */
volatile uint8_t  k230_req_csi0;                   /* 1 = 请求 K230 切回 CSI0 摄像头 */
volatile uint8_t  k230_cls[K230_MAX_BOX];
volatile int16_t  k230_cx[K230_MAX_BOX];           /* 底边中点像素 x */
volatile int16_t  k230_cy[K230_MAX_BOX];           /* 底边中点像素 y */
volatile float    k230_gx[K230_MAX_BOX];           /* 地面 X，mm（右正左负） */
volatile float    k230_gy[K230_MAX_BOX];           /* 地面 Y，mm（车前距离） */
volatile float    k230_gd[K230_MAX_BOX];           /* 直线距离，mm */
volatile uint32_t k230_frame_cnt;                  /* 收到并校验通过的总帧数 */
volatile uint8_t  k230_ack_pending;                /* 主循环里回一个 'K' 给 K230 */

/* 视觉诊断统计（供每次上电的日志记录） */
volatile uint32_t k230_uart_bytes;                 /* USART3 收到的总字节数 */
volatile uint32_t k230_green_cnt;                  /* 含类别 0（绿方块）的帧数 */
volatile uint32_t k230_first_ms = 0xFFFFFFFFu;     /* 首帧时间，0xFFFFFFFF=未收到 */
volatile uint16_t k230_green_cx;                   /* 最近一次绿方块底边中点 */
volatile uint16_t k230_green_cy;
volatile uint8_t  k230_last_cls;                   /* 最近一帧最后一个目标的类别 */
volatile uint8_t  k230_last_n;                     /* 最近一帧目标个数 */

/* 1 = 用软件位翻转方式驱动 BMI088（排除硬件 SPI 配置问题）；0 = 用硬件 SPI2 */
#define BMI_USE_BITBANG  0

/* BMI088 结果（ST-Link 可直接读取） */
volatile uint8_t bmi_status;       /* 0=正常；bit0=加速度计ID错；bit1=陀螺仪ID错；bit2=SPI通信失败 */
volatile uint8_t bmi_id_acc;       /* 应为 0x1E */
volatile uint8_t bmi_id_gyro;      /* 应为 0x0F */
volatile int16_t bmi_gyro_raw[3];  /* 陀螺仪原始值，32.768 LSB/dps（±1000dps） */
volatile int16_t bmi_acc_raw[3];   /* 加速度原始值，5460 LSB/g（±6g） */
volatile uint8_t bmi_cfg[8];       /* 回读配置：0~3=ACC 0x40/0x41/0x7C/0x7D，4~7=GYRO 0x0F/0x10/0x11/0x15 */
volatile uint8_t bmi_dbg[20];      /* 数据寄存器原始回读，用于诊断 */
volatile uint32_t bmi_upd_cnt;     /* 六轴读取次数，确认主循环真的在刷新 */
volatile uint8_t bmi_upd_err;      /* bit0=陀螺仪读失败 bit1=加速度计读失败 */
volatile uint8_t bmi_dbg2[15];     /* 主循环里最近一次 6 轴读的原始字节 */
volatile uint8_t i2c_probe_bits;   /* I2C 探测：bit0=0x18 bit1=0x19 bit2=0x68 bit3=0x69 有 ACK */
volatile uint8_t i2c_idle;         /* bit0=SDA 空闲电平，bit1=SCL 空闲电平 */
volatile uint32_t main_heartbeat;  /* 主循环计数，用来确认程序真的在跑 */

/* 编码器累计计数，下标 0..3 = E1/E2/E3/E4，可用 ST-Link 直接读取 */
volatile int32_t enc_total[4];
static uint16_t  enc_last[4];
static TIM_HandleTypeDef *const enc_htim[4] = {&htim2, &htim3, &htim8, &htim4};

#define PWM_ARR         19999u          /* 200MHz / 20000 = 10kHz */
#define DEMO_DUTY       0.20f           /* 原 0.40，现降到一半 */

/* ================= 实车电机位置与安装方向（2026-12-05 确认） =================
 * 轮子实际位置：
 *   B = 左前(FL)   D = 右前(FR)
 *   A = 左后(RL)   C = 右后(RR)
 *
 * 正占空比下：B、D 向前；A、C 向后（电机装反）。
 * 所以逻辑“向前”时：A、C 取反，B、D 保持正。
 */
#define MOTOR_SIGN_A    (-1.0f)         /* 左后 RL */
#define MOTOR_SIGN_B    ( 1.0f)         /* 左前 FL */
#define MOTOR_SIGN_C    (-1.0f)         /* 右后 RR */
#define MOTOR_SIGN_D    ( 1.0f)         /* 右前 FR */

/* ---------------- 舵机参数（SG92R 360°连续旋转） ---------------- */
#define SERVO_STOP_US   1500u           /* 1.5ms 停转；停不住可在 1470~1530 微调 */
#define SERVO_FWD_US    600u            /* 正转：远低于 1500us，确保有明显转速 */
#define SERVO_REV_US    2000u           /* 反转：大于 1500us，越大越快 */
#define SERVO_MOVE_MS   500u            /* 正转/反转时间 */
#define SERVO_PAUSE_MS  3000u           /* 中间停止时间 */
#define SERVO_CYCLES    10u             /* 重复次数 */

/* ---------------- 爪子开合（与 SwServo 共用软件 PWM，信号线接 PA4） ----------------
 * 开爪行程长、动作时间长；闭爪行程短、动作时间短
 * 方向：2000us 为开，600us 为合（实车验证后修正）
 */
#define CLAW_OPEN_US    2000u           /* 开爪 */
#define CLAW_OPEN_MS    220u            /* 开爪持续时间 */
#define CLAW_CLOSE_US   600u            /* 闭爪 */
#define CLAW_CLOSE_MS   610u            /* 闭爪持续时间（原 110ms，加 0.5s 夹紧） */
#define CLAW_STOP_US    1500u           /* 停转脉宽 */

#define LED_PORT        GPIOG
#define LED_PIN         GPIO_PIN_7      /* 板载蓝色用户灯 */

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

#define STBY_PORT    GPIOF
#define STBY_PIN     GPIO_PIN_5

/* BMI088 片选（低电平有效） */
#define CS_ACC(x)    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define CS_GYRO(x)   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)

static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM15_Init(void);
static void MX_ENC_Init(void);
static void Encoder_Poll(void);
static void MX_SPI2_Init(void);
static uint8_t BMI088_Init(void);
static void BMI088_Update(void);
static void Servo_SetPulse(uint16_t us);
static void Servo_TestSequence(void);
static void Claw_Open(void);
static void Claw_Close(void);
static uint8_t Track_IsIsolated(uint8_t idx, uint8_t n);
static void Error_Handler(void);

static void Motor_SetDir(uint8_t idx, int8_t dir)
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

static void Motor_Set(uint8_t idx, float duty)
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

/* ================= 基础运动 + 陀螺仪航向闭环 =================
 * 坐标：x 向前、y 向左、yaw 逆时针为正（俯视）。
 * 本模块 +Z 朝下安装（静止时加速度 Z ≈ -1g）：
 *   物理逆时针角速度 = -(gz_raw - bias) / 32.768  [dps]
 *
 * 控制：
 *   1) 前进/后退/左右平移：陀螺仪锁航向，yaw 误差 -> 差动占空比 wc
 *   2) 原地旋转：目标 = 进入动作时的 yaw ± 90°，PD 控制到位后停
 *   3) 左右平移占空比 = 正常 ×1.5
 *   4) 全程按 20ms 记录陀螺仪到 Flash
 */

#define MOTION_DUTY          0.40f      /* 本次任务：40% 占空比前进 */
#define MOTION_STRAFE_GAIN   1.5f       /* 左右平移 150% */

/* 平移方向微调：航向锁住后若仍有斜移，再微调这两个前后分量
 * 左移偏后 -> 增大 STRAFE_TRIM_LEFT_VX（正值=向前）
 * 右移偏前 -> 减小 STRAFE_TRIM_RIGHT_VX（负值=向后）
 */
/* 左平移前向补偿：起步后 1.2s 内从 0.20 线性衰减到 0
 * 总冲量 = 0.5 × 0.20 × 1.2s = 0.12，与实测需要的补偿量相当；
 * 把修正集中在起步阶段，短距离左移也能及时补掉起步时的向后踢。 */
#define STRAFE_TRIM_LEFT_PEAK   0.20f
#define STRAFE_TRIM_LEFT_RAMP   1200u
#define STRAFE_TRIM_RIGHT_VX    0.0f

#define YAW_LSB_PER_DPS      32.768f    /* 陀螺仪 ±1000dps */
#define GYRO_CAL_MS          2000u      /* 上电静止前 2s 标定零偏 */
#define CTRL_PERIOD_MS       5u         /* 闭环控制周期 5ms */

#define GYRO_YAW_SCALE       1.0f       /* 陀螺比例系数：实车转360°后按显示值修正 */
/* 静止零偏在线跟踪（ZUPT）：编码器连续静止且角速度很小时冻结航向积分 */
#define GYRO_ZUPT_STILL_MS   120u
#define GYRO_ZUPT_STILL_TICKS 2
#define GYRO_ZUPT_RATE_DPS   1.5f
#define GYRO_ZUPT_ALPHA      0.02f

/* 平移航向保持：yaw误差(deg) -> 期望角速度(dps) -> 差动占空比 */
#define HOLD_RATE_KP         3.0f
#define HOLD_RATE_MAX        45.0f
#define HOLD_DUTY_KR         0.0025f
#define HOLD_DUTY_MAX        0.16f
#define HOLD_KI              0.012f
#define HOLD_I_MAX           30.0f

/* 原地旋转：角度 -> 期望角速度 -> 速度环(前馈+PI) -> 占空比
 * 速度环积分负责补掉静摩擦，避免“差十几度时占空比太小、车卡住不动”
 */
#define ROT_RATE_KP          2.0f      /* dps per deg */
#define ROT_RATE_MAX         130.0f    /* 期望角速度上限 */
#define ROT_FF_PER_DPS       0.0028f   /* 期望角速度前馈: duty per dps */
#define ROT_RATE_KR          0.0022f   /* 速度误差 -> duty */
#define ROT_RATE_KI          0.0080f   /* 速度误差积分 -> duty */
#define ROT_INT_MAX          0.10f     /* 积分输出限幅(duty) */
#define ROT_DUTY_MAX         0.45f     /* 旋转最大占空比（调大，防卡住） */
#define ROT_MIN_DUTY         0.18f     /* 离目标较远时的最小占空比，硬顶过静摩擦 */
#define ROT_MIN_ANGLE_DEG    15.0f     /* 低于该误差后交给速度环收尾 */
#define ROT_TOL_DEG          2.0f
#define ROT_TOL_RATE_DPS     12.0f
#define ROT_TIMEOUT_MS       5000u

typedef enum
{
    MOVE_STOP = 0,
    MOVE_TRANSLATE = 1,
    MOVE_ROTATE = 2
} MoveType;

typedef struct
{
    MoveType type;
    float vx;           /* +前进 / -后退 */
    float vy;           /* +左移 / -右移 */
    float dir;          /* 旋转方向：+1 逆时针 / -1 顺时针 */
    float gain;         /* 占空比倍率：平移用 1.5 */
    uint32_t ms;        /* 停止/平移时长；旋转时为超时保护 */
} MotionStep;

static const MotionStep g_motion[] =
{
    { MOVE_STOP,      0.0f,  0.0f,  0.0f, 1.0f, 3000u},  /* 上电先静止 3s */
    { MOVE_TRANSLATE, 0.0f,  1.0f,  0.0f, 1.0f, 3000u},  /* 40% 占空比左平移 3s */
};

#define MOTION_STEPS  (sizeof(g_motion) / sizeof(g_motion[0]))

/* 运动 / 航向状态（ST-Link 可读） */
volatile uint8_t  motion_running;      /* 1=序列执行中 */
volatile uint8_t  motion_done;         /* 1=序列结束 */
volatile uint8_t  motion_step;         /* 当前动作序号 */
volatile uint32_t motion_total_ms;     /* 序列累计时间（用于记录时间戳） */
volatile float    gyro_yaw_deg;        /* 积分航向，逆时针为正 */
volatile float    gyro_rate_dps;       /* 当前物理角速度，逆时针为正 */
volatile float    gyro_bias_z;         /* 陀螺仪 Z 零偏（LSB） */
volatile uint8_t  gyro_ready;          /* 1=零偏标定完成 */

/* 距离记录模块（实现在下面的 Flash 记录区） */
static void Dist_MeasureStart(void);
static void Dist_MeasureUpdate(void);
static void Dist_MeasureFinish(void);
void DistLog_Boot(void);

/* 爪内目标倒车日志（实现在下面的 Flash 记录区，掉电保存） */
void ClawLog_Boot(void);
static void ClawLog_Record(uint8_t reason, uint32_t now);

/* 脱困到位后动作/视野日志（实现在下面的 Flash 记录区，掉电保存） */
void RecoverLog_Boot(void);
static void RecoverLog_OnArrival(uint32_t now);
static void RecoverLog_Task(uint32_t now);

static float   heading_integ;          /* 平移航向保持积分项 */
static float   rot_target_deg;         /* 当前旋转目标角 */
static float   rot_rate_integ;         /* 旋转速度环积分（克服静摩擦） */
static float   gyro_rate_filt;         /* 低通后的角速度，用于控制 */
static uint8_t gyro_zupt_active;       /* 1=静止中：冻结航向积分并跟踪零偏 */
static float   gyro_cal_sum;           /* 零偏标定累加 */
static uint16_t gyro_cal_n;            /* 零偏标定样本数 */
static uint8_t m_step;
static uint8_t m_started;
static uint32_t m_step_t0;
static uint32_t m_start_t0;

static float clampf(float v, float lo, float hi)
{
    if (v > hi) { return hi; }
    if (v < lo) { return lo; }
    return v;
}

/* 里程计静止判定结果，每 5ms 由 Track_OdoUpdate 更新 */
static void Gyro_SetStill(uint8_t still)
{
    gyro_zupt_active = still;
}

/* 用陀螺仪更新航向角，dt 单位秒；每 5ms 调用一次 */
static void Gyro_Update(float dt_s)
{
    float gz = (float)bmi_gyro_raw[2];
    float rate;

    if (gyro_ready == 0u)
    {
        gyro_cal_sum += gz;
        gyro_cal_n++;
        if (gyro_cal_n >= (uint16_t)(GYRO_CAL_MS / CTRL_PERIOD_MS))
        {
            gyro_bias_z = gyro_cal_sum / (float)gyro_cal_n;
            gyro_yaw_deg = 0.0f;
            gyro_rate_dps = 0.0f;
            gyro_rate_filt = 0.0f;
            gyro_ready = 1u;
        }
        return;
    }

    rate = -(gz - gyro_bias_z) / YAW_LSB_PER_DPS;   /* 逆时针为正 */
    gyro_rate_dps = rate;
    gyro_rate_filt += 0.25f * (rate - gyro_rate_filt);   /* 一阶低通，抑制噪声 */

    if (gyro_zupt_active != 0u)
    {
        /* 静止：冻结航向积分，并慢速跟踪零偏 */
        gyro_bias_z -= rate * YAW_LSB_PER_DPS * GYRO_ZUPT_ALPHA;
    }
    else
    {
        gyro_yaw_deg += rate * GYRO_YAW_SCALE * dt_s;
    }
}

/* 平移时的航向保持差动占空比（正=逆时针修正） */
static float Heading_Hold_Duty(void)
{
    float err = -gyro_yaw_deg;
    float rate_cmd;
    float duty;

    heading_integ += err * ((float)CTRL_PERIOD_MS / 1000.0f);
    heading_integ = clampf(heading_integ, -HOLD_I_MAX, HOLD_I_MAX);

    rate_cmd = clampf(HOLD_RATE_KP * err, -HOLD_RATE_MAX, HOLD_RATE_MAX);
    duty = HOLD_DUTY_KR * (rate_cmd - gyro_rate_filt) + HOLD_KI * heading_integ;

    return clampf(duty, -HOLD_DUTY_MAX, HOLD_DUTY_MAX);
}

/* 原地旋转：角度环 + 速度环（前馈 + PI），*done=1 表示已到 ±90° */
static float Rotate_Duty(float *err_out, uint8_t *done)
{
    float err = rot_target_deg - gyro_yaw_deg;
    float rate_cmd;
    float rate_err;
    float duty;
    float dt = (float)CTRL_PERIOD_MS / 1000.0f;

    *err_out = err;
    *done = 0u;

    if ((err <= ROT_TOL_DEG) && (err >= -ROT_TOL_DEG) &&
        (gyro_rate_filt <= ROT_TOL_RATE_DPS) && (gyro_rate_filt >= -ROT_TOL_RATE_DPS))
    {
        *done = 1u;
        return 0.0f;
    }

    rate_cmd = clampf(ROT_RATE_KP * err, -ROT_RATE_MAX, ROT_RATE_MAX);
    rate_err = rate_cmd - gyro_rate_filt;

    /* 速度误差积分：补掉静摩擦，让小车在最后几度也能慢慢转到位 */
    rot_rate_integ += ROT_RATE_KI * rate_err * dt;
    rot_rate_integ = clampf(rot_rate_integ, -ROT_INT_MAX, ROT_INT_MAX);

    /* 快到位时慢慢卸掉积分，避免冲过 90° */
    if ((err < 8.0f) && (err > -8.0f))
    {
        rot_rate_integ *= 0.95f;
    }

    duty = ROT_FF_PER_DPS * rate_cmd + ROT_RATE_KR * rate_err + rot_rate_integ;
    duty = clampf(duty, -ROT_DUTY_MAX, ROT_DUTY_MAX);

    /* 离目标还远时保证一个较大的最小占空比，直接压过静摩擦 */
    if ((err > ROT_MIN_ANGLE_DEG) && (duty >= 0.0f) && (duty < ROT_MIN_DUTY))
    {
        duty = ROT_MIN_DUTY;
    }
    if ((err < -ROT_MIN_ANGLE_DEG) && (duty <= 0.0f) && (duty > -ROT_MIN_DUTY))
    {
        duty = -ROT_MIN_DUTY;
    }

    return duty;
}

/* 直接按“占空比”计算四轮：wc 为差动占空比（正=逆时针） */
static void Motion_Apply(float vx, float vy, float wc, float gain)
{
    float base = MOTION_DUTY * gain;
    float fl = (vx - vy) * base - wc;   /* 左前 B */
    float fr = (vx + vy) * base + wc;   /* 右前 D */
    float rl = (vx + vy) * base - wc;   /* 左后 A */
    float rr = (vx - vy) * base + wc;   /* 右后 C */

    Motor_Set(1, fl * MOTOR_SIGN_B);
    Motor_Set(3, fr * MOTOR_SIGN_D);
    Motor_Set(0, rl * MOTOR_SIGN_A);
    Motor_Set(2, rr * MOTOR_SIGN_C);
}

static void Motion_EnterStep(uint8_t idx)
{
    m_step = idx;
    motion_step = idx;
    m_step_t0 = HAL_GetTick();
    heading_integ = 0.0f;
    rot_rate_integ = 0.0f;

    if (g_motion[idx].type == MOVE_ROTATE)
    {
        rot_target_deg = gyro_yaw_deg + (g_motion[idx].dir * 90.0f);
    }

    /* 进入“前进”动作：开始记录编码器和陀螺仪 */
    if (idx == 1u)
    {
        Dist_MeasureStart();
    }
}

static void Motion_NextStep(void)
{
    uint8_t next = (uint8_t)(m_step + 1u);

    /* 离开“前进”动作：结算本次距离并写入 Flash */
    if (m_step == 1u)
    {
        Dist_MeasureFinish();
    }

    if (next >= MOTION_STEPS)
    {
        Motion_Apply(0.0f, 0.0f, 0.0f, 1.0f);
        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_RESET);
        motion_running = 0;
        motion_done = 1;
        m_step = next;
        motion_step = next;
        return;
    }

    /* 从“上电静止”进入第一个正式动作时，把当前航向作为 0° 基准 */
    if ((m_step == 0u) && (next == 1u) && (gyro_ready != 0u))
    {
        gyro_yaw_deg = 0.0f;
    }

    Motion_EnterStep(next);

    if (g_motion[next].type == MOVE_TRANSLATE)
    {
        Motion_Apply(g_motion[next].vx, g_motion[next].vy, 0.0f, g_motion[next].gain);
    }
    else
    {
        Motion_Apply(0.0f, 0.0f, 0.0f, 1.0f);
    }
}

/* 主循环每 5ms 调用：运动序列 + 航向闭环 */
static void Motion_Task(void)
{
    uint32_t now = HAL_GetTick();
    const MotionStep *s;

    if (m_step >= MOTION_STEPS)
    {
        return;
    }

    if (!m_started)
    {
        m_started = 1;
        m_start_t0 = now;
        motion_running = 1;
        motion_done = 0;
        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        Motion_EnterStep(0);
        Motion_Apply(0.0f, 0.0f, 0.0f, 1.0f);
        return;
    }

    motion_total_ms = now - m_start_t0;
    s = &g_motion[m_step];

    switch (s->type)
    {
    case MOVE_ROTATE:
        if (gyro_ready != 0u)
        {
            float err;
            uint8_t done;
            float wc = Rotate_Duty(&err, &done);

            if ((done != 0u) || ((now - m_step_t0) >= s->ms))
            {
                Motion_Apply(0.0f, 0.0f, 0.0f, 1.0f);
                Motion_NextStep();
            }
            else
            {
                Motion_Apply(0.0f, 0.0f, wc, 1.0f);
            }
        }
        else
        {
            /* 陀螺仪不可用时退化为开环旋转 700ms */
            if ((now - m_step_t0) >= 700u)
            {
                Motion_Apply(0.0f, 0.0f, 0.0f, 1.0f);
                Motion_NextStep();
            }
            else
            {
                Motion_Apply(0.0f, 0.0f, s->dir * MOTION_DUTY, 1.0f);
            }
        }
        break;

    case MOVE_TRANSLATE:
        if ((now - m_step_t0) >= s->ms)
        {
            Motion_Apply(0.0f, 0.0f, 0.0f, 1.0f);
            Motion_NextStep();
        }
        else
        {
            float wc = (gyro_ready != 0u) ? Heading_Hold_Duty() : 0.0f;

            Dist_MeasureUpdate();   /* 记录本次前进过程中的航向偏差 */
            float vx_cmd = s->vx;

            if (s->vy > 0.0f)
            {
                uint32_t el = now - m_step_t0;

                if (el < STRAFE_TRIM_LEFT_RAMP)
                {
                    vx_cmd += STRAFE_TRIM_LEFT_PEAK *
                              (1.0f - (float)el / (float)STRAFE_TRIM_LEFT_RAMP);
                }
            }
            else if (s->vy < 0.0f)
            {
                vx_cmd += STRAFE_TRIM_RIGHT_VX;
            }

            Motion_Apply(vx_cmd, s->vy, wc, s->gain);
        }
        break;

    default:    /* MOVE_STOP */
        Motion_Apply(0.0f, 0.0f, 0.0f, 1.0f);
        if ((now - m_step_t0) >= s->ms)
        {
            Motion_NextStep();
        }
        break;
    }
}

/* ================= 视觉引导：绕开蓝色干扰 + 连续抓取两个绿色方块 =================
 * 上电后先静止 4s，再 20% 前进 1.5s、40% 前进 1.5s（看到绿目标会提前结束），
 * 然后进入视觉跟踪：
 *   - 目标点偏离画面中心 > 48px：原地转向对准；已对准：20% 前进
 * 流程：
 *   0) 开始运动时开爪一次；
 *   1) 抓一个绿方块（优先落单目标）：接触判据为地面距离与横向都进入抓取范围
 *      -> 停车、闭爪，并进入 0.6s 误抓确认；
 *   2) 抓到绿色目标后直接导航去安全区入口：用“陀螺仪航向 + 编码器里程”
 *      推算自己在 3000x3000 场地里的位置，按固定路径返回（默认红区左区）：
 *      红区 (1500,700) -> 原地转 -90° 朝 (1500,0) -> 平移对中 -> 前进到 y=320 -> 停车开爪；
 *      蓝区 (1500,2300) -> 原地转 +90° 朝 (1500,3000) -> 平移对中 -> 前进到 y=2680 -> 停车开爪。
 * 蓝色干扰（类别 3）：
 *   - 抓取范围只有车前 140mm×70mm 的正前方开口（两条短边被夹爪挡住），
 *     横向 |x| <= 65mm 的目标一定进爪、|x| >= 75mm 的一定不进爪，
 *     所以近距离会先把绿色横向对准到规划位置（|x| <= 53mm ± 12mm），
 *     同时把所有可能进爪的蓝色推到 75mm 以外，再闭爪；
 *   - 挡在车前 ±90mm 走廊、且比绿目标更近时，横向平移约 150mm 让开，
 *     绕行过程中目标暂时丢失也继续按编码器里程走完让开距离；
 * 目标扎堆：
 *   - 选中绿块 60mm 内有其它绿/蓝目标 -> 闭爪、朝目标原坐标冲过去（再多冲
 *     150mm），撞完立刻判定：有落单绿目标就去抓；还有目标但没落单就继续撞；
 *     视野里没目标就原地旋转搜索。
 * 误抓：
 *   - 闭爪后 0.6s 内、以及之后任意时刻，只要爪子范围内出现蓝色 -> 开爪 +
 *     倒车，直到蓝方块离开爪内，然后回到第一阶段重新找绿色目标；
 * 视野丢失：
 *   - 目标记忆不再过期，丢失后按“最后一次位置 + 编码器位移 + 陀螺仪转角”
 *     回到目标附近；到附近仍看不到就原地旋转搜索，任务完成前不停车。
 * 只抓类别 0（green_cube）。
 */
#define TRACK_START_STOP_MS   4000u     /* 上电先静止 4s */
#define TRACK_START_FWD_MS    1500u     /* 然后 20% 占空比前进 1.5s */
#define TRACK_START_FWD_DUTY  0.20f
#define TRACK_START_FWD2_MS   1500u     /* 再以 40% 占空比前进 1.5s */
#define TRACK_START_FWD2_DUTY 0.40f
#define TRACK_DUTY            0.20f
#define TRACK_MIN_DUTY        0.22f     /* 实测低于 20% 轮子容易卡住：非零命令都抬到这个值 */
/* 左右平移时任意轮的最低占空比下限 = 原下限的 1.25 倍（0.275） */
#define TRACK_STRAFE_MIN_DUTY (TRACK_MIN_DUTY * 1.25f)
#define TRACK_CENTER_PX       320
#define TRACK_DEADBAND_PX     32
#define TRACK_ALIGN_PX        48
#define TRACK_CONTACT_CY      350
#define TRACK_KP_TURN         0.0016f
#define TRACK_KP_STEER        0.0008f
#define TRACK_STEER_MAX       0.10f
#define TRACK_LOST_MS         800u
#define TRACK_CONFIRM_N       3u

/* 抓到绿色目标后：导航到安全区入口停车
 * 场地：3000mm x 3000mm 正方形；出发点2 所在角为 (0,0)，
 * +X 指向出发点1，+Y 指向出发点4。
 * 四个出发点均在对应角内侧 250mm、车头朝向场地中心 (1500,1500)。
 * 返回规则（左/右按“从场地中心向安全区边看”）：
 *   红区：先到 (1500,700)，原地转向朝 (1500,0)（-90°）；
 *   蓝区：先到 (1500,2300)，原地转向朝 (1500,3000)（+90°）；
 *   转向完成后请求 K230 从 CSI0 切到 CSI1（同一时刻只开一路摄像头），
 *   用 CSI1 检测目标安全区框下边中点，换算成地面坐标并转为场地世界坐标；
 *   之后不再使用视觉导航：保持车头朝向不变，左右平移使小车 X 与目标区 X 一致，
 *   再以 15% 占空比前进到目标区坐标处，到达后额外以 15% 占空比前进 3s，
 *   随后永久停车并张开夹爪。
 */

/* ================= 比赛抽签临时配置（临时改动只改下面两行） =================
 * MATCH_START_POINT：出发点编号 1 / 2 / 3 / 4
 * MATCH_TEAM_BLUE  ：0 = 红方（送回红色安全区左区）
 *                    1 = 蓝方（送回蓝色安全区左区）
 * 坐标系：出发点2 所在角为 (0,0)，+X 指向出发点1，+Y 指向出发点4；
 *   出发点1：(2750,250)，航向 135°
 *   出发点2：(250,250)， 航向 45°
 *   出发点3：(2750,2750)，航向 225°
 *   出发点4：(250,2750)， 航向 315°
 */
#define MATCH_START_POINT      3
#define MATCH_TEAM_BLUE        1
/* ========================================================================== */

#define NAV_FIELD_SIZE_MM     3000.0f
#define NAV_START_INSET_MM     250.0f
#if MATCH_START_POINT == 1
#define NAV_START_X_MM        (NAV_FIELD_SIZE_MM - NAV_START_INSET_MM)  /* 2750 */
#define NAV_START_Y_MM         NAV_START_INSET_MM                        /* 250 */
#define NAV_START_HEADING_DEG  135.0f
#elif MATCH_START_POINT == 2
#define NAV_START_X_MM         NAV_START_INSET_MM                        /* 250 */
#define NAV_START_Y_MM         NAV_START_INSET_MM                        /* 250 */
#define NAV_START_HEADING_DEG  45.0f
#elif MATCH_START_POINT == 3
#define NAV_START_X_MM        (NAV_FIELD_SIZE_MM - NAV_START_INSET_MM)  /* 2750 */
#define NAV_START_Y_MM        (NAV_FIELD_SIZE_MM - NAV_START_INSET_MM)  /* 2750 */
#define NAV_START_HEADING_DEG  225.0f
#elif MATCH_START_POINT == 4
#define NAV_START_X_MM         NAV_START_INSET_MM                        /* 250 */
#define NAV_START_Y_MM        (NAV_FIELD_SIZE_MM - NAV_START_INSET_MM)  /* 2750 */
#define NAV_START_HEADING_DEG  315.0f
#else
#error "MATCH_START_POINT must be 1, 2, 3 or 4"
#endif

/* 返回安全区选择：1=蓝区（y=3000 边），0=红区（y=0 边） */
#define NAV_RETURN_BLUE        MATCH_TEAM_BLUE
/* 左右区选择：1=左区，0=右区（按从场地中心向安全区边看）；
 * 题目要求：红方、蓝方均送到各自安全区的左区，因此固定为 1 */
#define NAV_RETURN_LEFT        1

#if NAV_RETURN_BLUE
#define NAV_PRE_X_MM          1500.0f   /* 返回蓝区：先到 (1500,2300) */
#define NAV_PRE_Y_MM          2300.0f
#define NAV_ZONE_HEADING_DEG   90.0f    /* 原地转向后车头指向 (1500,3000) */
#define NAV_ZONE_LEFT_CLS      4u       /* blue_safe_zone_left */
#define NAV_ZONE_RIGHT_CLS     5u       /* blue_safe_zone_right */
#define NAV_STRAFE_SIGN       (-1.0f)   /* 朝 +Y 时 vy>0 向 -X */
#define NAV_ENTRY_DIR         ( 1.0f)   /* 前进时 y 增大 */
#else
#define NAV_PRE_X_MM          1500.0f   /* 返回红区：先到 (1500,700) */
#define NAV_PRE_Y_MM           700.0f
#define NAV_ZONE_HEADING_DEG  (-90.0f)  /* 原地转向后车头指向 (1500,0) */
#define NAV_ZONE_LEFT_CLS      6u       /* red_safe_zone_left */
#define NAV_ZONE_RIGHT_CLS     7u       /* red_safe_zone_right */
#define NAV_STRAFE_SIGN       ( 1.0f)   /* 朝 -Y 时 vy>0 向 +X */
#define NAV_ENTRY_DIR         (-1.0f)   /* 前进时 y 减小 */
#endif
#if NAV_RETURN_LEFT
#define NAV_ZONE_CLS           NAV_ZONE_LEFT_CLS
#else
#define NAV_ZONE_CLS           NAV_ZONE_RIGHT_CLS
#endif

#define NAV_CRUISE_DUTY       0.40f     /* 远距离巡航 */
#define NAV_FINAL_DUTY        0.15f     /* 靠近安全区/到达安全区：15% 占空比前进 */
#define NAV_EXTRA_FWD_MS      3000u     /* 到达区域坐标后额外前进 3s */
#define NAV_ALIGN_X_TOL_MM    12.0f     /* 横向对齐判定容差 */
#define NAV_ARRIVE_Y_TOL_MM    5.0f     /* 到达区域 Y 的判定容差 */
#define NAV_NEAR_MM           500.0f    /* 距预点这么近就降速 */
#define NAV_ARRIVE_MM          50.0f    /* 到预点的判定距离 */
#define NAV_TURN_TOL_DEG      4.0f      /* 航向对准容差 */
#define NAV_K_HEAD            0.0060f   /* 航向误差 -> 差动占空比 */
#define NAV_STEER_MAX         0.10f     /* 行进中的航向纠偏上限 */
#define NAV_AVOID_MM          150.0f    /* 导航途中遇到蓝色：横向让开距离 */

/* ================= 安全区限制 =================
 * 场地安全区几何（世界坐标 mm）：
 *   红色安全区：x 1200~1800，y 0~400
 *   蓝色安全区：x 1200~1800，y 2600~3000
 * ① 不得进入对方阵营安全区：在 Track_DriveXY 中预测下一周期位置，若将从外侧
 *    进入对方安全区（外扩 SAFE_ZONE_GUARD_MM 的保护带）则直接停车；
 * ② 不得选取安全区内的目标：在 Group_Capture 中把落入红/蓝安全区
 *    （外扩 SAFE_ZONE_TARGET_MARGIN_MM）的目标过滤掉。
 */
#define SAFE_ZONE_X_MIN             1200.0f
#define SAFE_ZONE_X_MAX             1800.0f
#define SAFE_RED_ZONE_Y_MAX          400.0f
#define SAFE_BLUE_ZONE_Y_MIN        2600.0f
#define SAFE_ZONE_TARGET_MARGIN_MM    20.0f
#define SAFE_ZONE_GUARD_MM            30.0f

#if MATCH_TEAM_BLUE
#define OPP_ZONE_X_MIN   SAFE_ZONE_X_MIN
#define OPP_ZONE_X_MAX   SAFE_ZONE_X_MAX
#define OPP_ZONE_Y_MIN   0.0f
#define OPP_ZONE_Y_MAX   SAFE_RED_ZONE_Y_MAX
#define OPP_ZONE_CX      1500.0f
#define OPP_ZONE_CY      200.0f
#else
#define OPP_ZONE_X_MIN   SAFE_ZONE_X_MIN
#define OPP_ZONE_X_MAX   SAFE_ZONE_X_MAX
#define OPP_ZONE_Y_MIN   SAFE_BLUE_ZONE_Y_MIN
#define OPP_ZONE_Y_MAX   3000.0f
#define OPP_ZONE_CX      1500.0f
#define OPP_ZONE_CY      2800.0f
#endif

static uint8_t Safe_InRect(float x, float y,
                           float x0, float x1, float y0, float y1)
{
    return ((x >= x0) && (x <= x1) && (y >= y0) && (y <= y1)) ? 1u : 0u;
}

/* 目标是否位于红/蓝安全区内（带少量余量，防止边界误差） */
static uint8_t Safe_TargetInSafeZone(float x, float y)
{
    float m = SAFE_ZONE_TARGET_MARGIN_MM;

    if ((x >= (SAFE_ZONE_X_MIN - m)) && (x <= (SAFE_ZONE_X_MAX + m)))
    {
        if (y <= (SAFE_RED_ZONE_Y_MAX + m))
        {
            return 1u;
        }
        if (y >= (SAFE_BLUE_ZONE_Y_MIN - m))
        {
            return 1u;
        }
    }
    return 0u;
}

/* 点是否位于对方阵营安全区保护带内 */
static uint8_t Safe_InOpponentGuard(float x, float y)
{
    float g = SAFE_ZONE_GUARD_MM;

    return Safe_InRect(x, y,
                       OPP_ZONE_X_MIN - g, OPP_ZONE_X_MAX + g,
                       OPP_ZONE_Y_MIN - g, OPP_ZONE_Y_MAX + g);
}

static float Safe_OppCenterDist2(float x, float y)
{
    float dx = x - OPP_ZONE_CX;
    float dy = y - OPP_ZONE_CY;
    return dx * dx + dy * dy;
}

#define TRACK_RED_LEFT_CLS    6u        /* 类别 6 = red_safe_zone_left */

/* 两个绿方块连续抓取 */
#define TRACK_PREOPEN_MM      100.0f    /* 接近目标 100mm 时开爪准备夹取 */
#define TRACK_LOCK_RADIUS_PX  120       /* 锁定跟踪：与上一帧目标位置的最大像素偏移 */
#define TRACK_LOCK_LOST_MS    600u      /* 锁定丢失超过该时间后重新选目标 */

/* 里程推算（视野丢失时保持相对位置） */
#define TRACK_MM_PER_TICK     0.2025f   /* 1768.7 counts/rev，轮径 114mm */
#define TRACK_FWD_SCALE       1.0f
/* 横移地面位移系数（2026-12-17 1200mm 闭环实测校正） */
#define TRACK_STRAFE_L        0.6557f   /* 左平移：实际位移 = 轮子滚动 × 0.6557 */
#define TRACK_STRAFE_R        0.6719f   /* 右平移：× 0.6719 */
/* 编码器通道 -> 车轮（2026-12-17 实测修正）：
 * enc_total[0]=TIM2(E1)=RL, [1]=TIM3(E2)=FL, [2]=TIM8(E3)=RR, [3]=TIM4(E4)=FR */
#define ENC_RAW_FL            1u
#define ENC_RAW_FR            3u
#define ENC_RAW_RL            0u
#define ENC_RAW_RR            2u
#define ENC_SIGN_FL          (-1.0f)
#define ENC_SIGN_FR          ( 1.0f)
#define ENC_SIGN_RL          (-1.0f)
#define ENC_SIGN_RR          ( 1.0f)
/* 横移方向/里程修正（2026-12-17 实车标定）：
 * 驱动叠加 TRIM=0.12；里程减掉轮式理想运动学中的前向分量（剪切修正） */
#define STRAFE_SKEW_L         0.1943f
#define STRAFE_SKEW_R         0.1853f
#define TRACK_STRAFE_FWD_TRIM 0.12f
#define TRACK_MEM_HOLD_MS     2000u     /* 兼容旧参数（记忆不再过期） */
#define TRACK_SEARCH_DUTY     0.26f     /* 看不到目标时原地旋转搜索的占空比 */
#define TRACK_KP_TURN_DEG     0.0040f   /* 按角度转向的比例系数 */
#define TRACK_KP_STEER_DEG    0.0025f   /* 按角度前进纠偏的比例系数 */
#define TRACK_ALIGN_DEG       18.0f     /* 推算模式下偏角超过该值先原地转 */

/* 蓝色干扰（障碍） */
#define TRACK_BLUE_CLS        3u
#define TRACK_OBS_CORR_MM     90.0f     /* 横向进入 ±90mm 视为挡路 */
#define TRACK_OBS_MIN_MM      20.0f
#define TRACK_OBS_MAX_MM      330.0f
#define TRACK_AVOID_MM        150.0f    /* 每次横向让开的距离 */
#define TRACK_AVOID_DUTY      0.22f

/* 爪内几何不再用“车前 70mm、左右各 70mm”这种矩形近似：
 * 实测数据见下面的 claw_poly_closed / claw_poly_open（车前地面 mm 坐标），
 * 抓取纵深、保证进爪 / 保证不进爪的横向半宽全部由标定形状推导。 */
#define TRACK_CUBE_HALF_MM    12.5f     /* 绿/蓝立方体半边长（棱长 25mm） */
#define TRACK_GRAB_SAFE_MM    3.0f      /* 蓝色在爪外再留的余量 */
#define TRACK_FINAL_MM        180.0f    /* 进入地面坐标精对准的距离 */
#define TRACK_ALIGN_TOL_MM    12.0f     /* 横向对准容差 */
#define TRACK_FINAL_STRAFE_K  0.0045f   /* 横向对准比例系数（占空比/mm） */

/* 误抓检测 / 倒车脱离：爪内判定直接用标定多边形 */
#define CLAW_MARGIN_MM        3.0f      /* 判定“已经在爪内”时向多边形内侧收的余量 */
#define CLAW_PRIO_MARGIN_MM   8.0f      /* “蓝色贴到爪口”判定向外放的余量 */
#define CLAW_CLOSED_EXPAND_MM 2.0f      /* 闭爪爪内范围向外扩大的距离 */

/* 新抓取流程：进入 100mm -> 停车开爪 0.5s -> 用开口/实体边把目标装进爪 ->
 * 目标越过开爪范围最上边（爪子开口）20mm 且爪内只有它时闭爪 */
#define GRAB_ENTRY_MM        100.0f     /* 进入该距离开始停车开爪 */
#define GRAB_OPEN_HOLD_MS     500u      /* 停车开爪的持续时间 */
#define CLAW_MOUTH_Y          93.0f     /* 开爪范围最上边 = 爪子开口的深度 mm */
#define CLAW_MOUTH_XL        -79.1f     /* 开口左端 mm（开爪多边形上边左顶点） */
#define CLAW_MOUTH_XR         87.4f     /* 开口右端 mm（开爪多边形上边右顶点） */
#define GRAB_CROSS_MM         20.0f     /* 目标要越过开口至少这么多 mm */
#define GRAB_INSERT_DUTY      0.22f     /* 装爪时前进 / 对开口的横移占空比 */
#define GRAB_SWEEP_DUTY       0.22f     /* 用实体边拨开其他目标的横移占空比 */
#define GRAB_ACT_MS           300u      /* 一次“实体边横拨”或“短促后抖”的持续时间 */

/* 爪尖前推：用实体边最上面的端点（爪尖）把挡路的其他物体往前顶走。
 * 左爪尖从物体坐标右边 10mm 推，右爪尖从左边 10mm 推，
 * 不直接对着物体中心戳，让物体顺着爪尖侧面滑出去。 */
#define CLAW_TIP_DX_MM        10.0f     /* 爪尖相对物体坐标的横向偏置 */
#define CLAW_TIP_ALIGN_MM      6.0f     /* 爪尖对位容差 */
#define CLAW_TIP_PUSH_MM      40.0f     /* 每次至少把物体往前顶 40mm */
#define CLAW_TIP_MAX_MS      1500u      /* 单次爪尖动作的最长时间 */
#define CLAW_TIP_COOLDOWN_MS 1200u      /* 两次爪尖推之间的间隔 */
#define TRACK_VERIFY_MS       600u      /* 闭爪后确认时间 */
#define TRACK_REVERSE_DUTY    0.22f
#define TRACK_REVERSE_MAX_MM  300.0f
#define TRACK_REVERSE_MAX_MS  3000u
#define TRACK_CLEAR_MS        250u      /* 蓝方块离开爪内持续这么久才算脱开 */
#define TRACK_BACK200_MM      200.0f    /* 爪内检测不合格：开爪后倒车距离 */
#define TRACK_BACK200_MS      4000u     /* 倒车 200mm 的最长时间上限 */

/* track_mode */
#define TMODE_NORMAL   0u
#define TMODE_AVOID    1u
#define TMODE_VERIFY   2u
#define TMODE_REVERSE  3u
#define TMODE_SCATTER  4u       /* 目标聚在一起：闭爪冲撞 -> 后退 -> 观察 */
#define TMODE_BACK200  5u       /* 爪内检测不合格：开爪后固定倒车 200mm 再重新选目标 */

/* 爪内目标倒车日志的触发原因 */
#define CLAWLOG_REASON_VERIFY_FAIL  1u  /* 闭爪后爪内检测不合格（不是恰好 1 个绿色） */
#define CLAWLOG_REASON_IMMEDIATE    2u  /* 闭爪期间发现蓝色贴爪或绿色 >= 2，立即倒车 */
#define CLAWLOG_REASON_CRASH_BACK   3u  /* 聚团冲撞结束后的倒车 */

/* 多个目标聚在一起时：先撞散再抓 */
#define SCATTER_CLUSTER_MM    60.0f     /* 两个目标相距小于该值视为聚在一起/落单判定半径 */
#define SCATTER_NEAR_MM       380.0f    /* 只考虑车前这个距离内的目标 */
#define SCATTER_DUTY          0.60f     /* 冲撞占空比 */
#define SCATTER_MAX_MS        2500u     /* 冲撞最长时间（安全上限，不按距离写死） */
#define SCATTER_HIT_MM        50.0f     /* 兼容旧参数（现在按原坐标距离判定） */
#define SCATTER_EXTRA_MM      150.0f    /* 到达目标原坐标后继续往前冲 150mm */
#define SCATTER_SETTLE_MS     150u      /* 撞完停车等一帧新数据再判定 */
#define SCATTER_BACK_DUTY     0.25f     /* 后退占空比 */
#define SCATTER_BACK_MM       120.0f    /* 后退距离 */
#define SCATTER_BACK_MS       600u      /* 后退最长时间 */
#define SCATTER_OBSERVE_MS    600u      /* 后退后停车观察时间 */
#define SCATTER_COOLDOWN_MS   1500u     /* 两次冲撞之间的最小间隔（不限次数） */

static uint8_t  track_inited;
static uint8_t  startup_skip;        /* 1 = 起步的 40% 段因看到目标提前结束 */
static uint8_t  track_done;          /* 1 = 抓满两个，永久停车 */
static uint32_t track_t0;
static uint32_t track_last_cnt;      /* 最近一次看到的帧计数 */
static uint32_t track_frame_ms;      /* 最近一次收到新帧的时间 */
static uint8_t  track_contact_cnt;
/* 爪子动作标志 */
static uint8_t  claw_opened;         /* 开始移动时的第一次开爪已执行 */
static uint8_t  claw_preopened;      /* 接近第二个目标时的第二次开爪已执行 */
static uint8_t  claw_ready;          /* 1 = 爪子当前是张开的，可以夹取 */

/* 撞散目标群 */
static uint8_t  scatter_step;        /* 0=闭爪 1=冲撞 2=后退 3=观察 */
static uint32_t scatter_t0;
static float    scatter_dist;
static uint32_t scatter_cool_ms;     /* 上次冲撞结束时间 */
static float    scatter_goal_dist;   /* 起撞前锁定的“到目标原坐标”的前进距离 */
static float    scatter_yaw;         /* 起撞前锁定的冲撞方向（全局航向） */
static uint8_t  grab_phase;          /* 0=抓绿方块（1 保留） 3=去红色安全区 4=已到安全区 */
static uint8_t  lock_valid;          /* 第二阶段目标锁定有效 */
static int16_t  lock_cx;
static int16_t  lock_cy;
static uint32_t lock_ms;

/* 工作模式 / 绕行 / 误抓 */
static uint8_t  track_mode;          /* TMODE_* */
static uint32_t mode_t0;
static uint8_t  avoid_side;          /* 0=向左让 1=向右让 */
static float    avoid_dist;          /* 已经让开的横向距离 mm */
static uint8_t  verify_blue;         /* 闭爪确认期间爪子区域出现过蓝色/多个目标 */
static uint8_t  verify_green_ok;     /* 闭爪确认期间出现过“爪内恰好 1 个绿色” */
static uint32_t blue_clear_ms;       /* 最近一次看到蓝色在爪内的时间 */
static float    rev_dist;            /* 误抓倒车距离 mm */

/* 目标记忆（车体坐标：+X 右，+Y 前，mm） */
static uint8_t  mem_valid;
static float    mem_x;
static float    mem_y;
static uint32_t mem_ms;

/* 抓取几何规划 */
static uint8_t  misgrab_cnt;         /* 连续误抓次数（用于逐步加大余量） */
static float    grab_offset;         /* 期望绿方块在车体的横向位置 mm（右正） */
static uint8_t  grab_ok;             /* 0 = 当前几何无法避开蓝色，先不要夹 */
static uint8_t  align_active;        /* 近距离横向对准的滞环状态 */

/* 新抓取流程状态 */
static uint8_t  grab_step;           /* 0=接近 1=停车开爪 2=装爪 3=已完成 */
static uint32_t grab_t0;             /* 当前步骤的起始时间 */
static uint8_t  grab_act;            /* 1=用实体边横拨 2=短促后抖 */
static int8_t   grab_act_dir;        /* 横拨方向：+1 向左，-1 向右 */
static uint32_t grab_act_t0;         /* 当前拨/抖动作的起始时间 */
static uint8_t  grab_tries;          /* 合爪前清理多余目标的次数 */
static uint8_t  push_phase;          /* 0=不推 1=爪尖对位 2=爪尖前推 */
static int8_t   push_side;           /* +1 用左爪尖，-1 用右爪尖 */
static float    push_x;              /* 被推目标的当前横向位置 mm */
static float    push_y;              /* 被推目标的当前深度 mm */
static float    push_y0;             /* 开始前推时的深度 mm */
static uint32_t push_t0;             /* 本次爪尖动作的起始时间 */
static uint32_t push_cool_ms;        /* 上次爪尖动作结束的时间 */

/* 场地导航（抓到绿色目标后去安全区入口） */
volatile float   nav_x = NAV_START_X_MM;  /* 场地坐标 X，由 MATCH_START_POINT 决定 */
volatile float   nav_y = NAV_START_Y_MM;  /* 场地坐标 Y，由 MATCH_START_POINT 决定 */
volatile float   nav_yaw_deg;        /* 全局航向角，deg（初始 45°） */
static uint8_t   nav_phase;          /* 0=未开始 1=去预点 2=原地转向 3=等CSI1取区域坐标
                                        4=左右平移对齐X 5=前进到区域 6=额外前进3s后停车 */
static float     nav_zone_x;         /* CSI1 测到的目标安全区世界坐标 X */
static float     nav_zone_y;         /* CSI1 测到的目标安全区世界坐标 Y */
static uint8_t   nav_zone_ready;     /* 1 = 已提前/正常取到安全区坐标，无需再去预点或等待 */
static uint32_t  nav_extra_t0;       /* 到达区域后额外前进的起始时刻 */
static float     nav_avoid_dist;     /* 导航中绕蓝色已走的横向距离 */
static uint8_t   nav_avoid_side;     /* 0=向左让 1=向右让 */

/* 里程计：编码器 + 陀螺仪推算车体位移 */
static int32_t  odo_last[4];
static float    odo_yaw_last;
static float    odo_dx;              /* 本周期右移 mm */
static float    odo_dy;              /* 本周期前移 mm */
static float    last_vx;             /* 上一周期命令（用于判断运动方向） */
static float    last_vy;
static float    last_wc;
static uint8_t  odo_inited;
static uint16_t odo_still_cnt;       /* 编码器连续静止周期数（ZUPT） */

/* 当前状态（写日志用）：0=等待4s 1=无数据/无目标 2=转向对准 3=前进 4=抓取确认/已接触
 * 5=绕行或按记忆前进 6=误抓倒车 7=已到安全区 8=场地导航中 9=撞散目标群
 * 10=原地旋转搜索（看不到目标时不停车） */
volatile uint8_t track_state;

/* ---------------- 爪内范围（实测标定） ----------------
 * 由 PC 端标定工具（爪内范围标定/claw_zone_tool.py）在 640x360 画面上点出爪内
 * 轮廓，再按 K230_PixelToGround() 相同的地面单应性换算成车前地面 mm 坐标：
 * x 右正、y 前正，原点在车头中轴线与车头交点。两张表分别是闭爪 / 开爪状态下
 * 的爪内区域，顶点沿多边形一周排列，首点不重复。
 */
#define CLAW_POLY_N 10u

static const float claw_poly_closed[CLAW_POLY_N][2] = {
    {  64.7f,  49.0f }, {  33.4f,  31.0f }, { -27.0f,  31.2f }, { -57.7f,  49.4f },
    { -58.0f,  50.8f }, { -53.8f,  79.7f }, { -34.4f, 100.5f }, {  43.0f, 100.2f },
    {  61.8f,  79.3f }, {  65.0f,  50.4f }
};

static const float claw_poly_open[CLAW_POLY_N][2] = {
    { 109.4f,  29.7f }, {-103.0f,  30.4f }, {-109.4f,  53.9f }, {-101.5f,  73.2f },
    { -98.3f,  79.0f }, { -79.1f,  93.3f }, {  87.4f,  92.7f }, { 106.2f,  78.3f },
    { 109.2f,  72.5f }, { 116.5f,  53.1f }
};

/* 射线法：点是否在多边形内 */
static uint8_t Claw_PointIn(const float poly[CLAW_POLY_N][2], float x, float y)
{
    uint8_t i;
    uint8_t j = (uint8_t)(CLAW_POLY_N - 1u);
    uint8_t in = 0u;

    for (i = 0u; i < CLAW_POLY_N; i++)
    {
        float yi = poly[i][1];
        float yj = poly[j][1];

        if (((yi > y) != (yj > y))
            && (x < (poly[j][0] - poly[i][0]) * (y - yi) / (yj - yi) + poly[i][0]))
        {
            in = (in != 0u) ? 0u : 1u;
        }
        j = i;
    }
    return in;
}

/* 点到多边形边界的最短距离 mm */
static float Claw_EdgeDist(const float poly[CLAW_POLY_N][2], float x, float y)
{
    float best = 1.0e9f;
    uint8_t i;
    uint8_t j = (uint8_t)(CLAW_POLY_N - 1u);

    for (i = 0u; i < CLAW_POLY_N; i++)
    {
        float ax = poly[j][0];
        float ay = poly[j][1];
        float bx = poly[i][0];
        float by = poly[i][1];
        float abx = bx - ax;
        float aby = by - ay;
        float len2 = abx * abx + aby * aby;
        float t = 0.0f;
        float d;

        if (len2 > 1e-6f)
        {
            t = ((x - ax) * abx + (y - ay) * aby) / len2;
            if (t < 0.0f) { t = 0.0f; }
            if (t > 1.0f) { t = 1.0f; }
        }
        d = sqrtf((x - (ax + t * abx)) * (x - (ax + t * abx))
                  + (y - (ay + t * aby)) * (y - (ay + t * aby)));
        if (d < best)
        {
            best = d;
        }
        j = i;
    }
    return best;
}

/* 是否在爪内多边形里：margin > 0 要求离边界至少 margin（更严），
 * margin < 0 允许超出边界 |margin|（更宽松） */
static uint8_t Claw_InPoly(const float poly[CLAW_POLY_N][2], float x, float y, float margin)
{
    uint8_t inside = Claw_PointIn(poly, x, y);

    if (margin >= 0.0f)
    {
        return (uint8_t)((inside != 0u) && (Claw_EdgeDist(poly, x, y) >= margin));
    }
    return (uint8_t)((inside != 0u) || (Claw_EdgeDist(poly, x, y) <= -margin));
}

/* 多边形在深度 y 处的横向范围 mm（lo < 0 < hi） */
static void Claw_XRangeAt(const float poly[CLAW_POLY_N][2], float y, float *lo, float *hi)
{
    float ymin = poly[0][1];
    float ymax = poly[0][1];
    float mn = 1.0e9f;
    float mx = -1.0e9f;
    uint8_t i;
    uint8_t j = (uint8_t)(CLAW_POLY_N - 1u);

    for (i = 1u; i < CLAW_POLY_N; i++)
    {
        if (poly[i][1] < ymin) { ymin = poly[i][1]; }
        if (poly[i][1] > ymax) { ymax = poly[i][1]; }
    }
    if (y < ymin) { y = ymin; }
    if (y > ymax) { y = ymax; }

    for (i = 0u; i < CLAW_POLY_N; i++)
    {
        float yi = poly[i][1];
        float yj = poly[j][1];

        if ((yi > y) != (yj > y))
        {
            float x = poly[i][0] + (y - yi) / (yj - yi) * (poly[j][0] - poly[i][0]);

            if (x < mn) { mn = x; }
            if (x > mx) { mx = x; }
        }
        j = i;
    }
    if (mn > mx)
    {
        mn = 0.0f;
        mx = 0.0f;
    }
    *lo = mn;
    *hi = mx;
}

/* 闭爪多边形的最浅/最深中点 = 闭爪时车停下的目标深度 */
static float Claw_StopDepth(void)
{
    float ymin = claw_poly_closed[0][1];
    float ymax = ymin;
    uint8_t i;

    for (i = 1u; i < CLAW_POLY_N; i++)
    {
        if (claw_poly_closed[i][1] < ymin) { ymin = claw_poly_closed[i][1]; }
        if (claw_poly_closed[i][1] > ymax) { ymax = claw_poly_closed[i][1]; }
    }
    return (ymin + ymax) * 0.5f;
}

/* 停车深度处闭爪区域较窄一侧的半宽：“一定能进爪”的横向半宽 */
static float Claw_InHalf(void)
{
    float lo;
    float hi;

    Claw_XRangeAt(claw_poly_closed, Claw_StopDepth(), &lo, &hi);
    return (hi < -lo) ? hi : -lo;
}

/* 停车深度处闭爪区域较宽一侧的半宽：判断“蓝色会不会被夹住”的基准 */
static float Claw_GrabHalf(void)
{
    float lo;
    float hi;

    Claw_XRangeAt(claw_poly_closed, Claw_StopDepth(), &lo, &hi);
    return (hi > -lo) ? hi : -lo;
}

/* 直接按占空比驱动四轮：vx 前进，vy 横移（正=左），wc 差动（正=逆时针）
 * 横移叠加 TRIM=0.12 抵消麦轮前后偏；并保证任意轮占空比不低于
 * TRACK_STRAFE_MIN_DUTY (= 1.25 × TRACK_MIN_DUTY)，防止慢轮卡住 */
static void Track_DriveXY(float vx, float vy, float wc)
{
    float wfl;
    float wfr;
    float wrl;
    float wrr;
    float vx_eff;

    /* 限制①：不得进入对方阵营安全区。
     * 用本周期指令方向 + 上一周期实际位移估算下一周期位置，若会从外侧进入
     * 对方安全区的保护带则停车，不让车再往禁区里走。 */
    if ((vx != 0.0f) || (vy != 0.0f))
    {
        float sp = sqrtf(vx * vx + vy * vy);

        if (sp > 0.001f)
        {
            float rad = nav_yaw_deg * 0.0174533f;
            float cr = cosf(rad);
            float sr = sinf(rad);
            float ux = vx / sp;
            float uy = vy / sp;
            /* 车体系：vx 前进，vy 向左；转到世界系 */
            float dwx = ux * cr - uy * sr;
            float dwy = ux * sr + uy * cr;
            float step = sqrtf(odo_dx * odo_dx + odo_dy * odo_dy);
            float nx;
            float ny;
            uint8_t cur_in;
            uint8_t nxt_in;
            uint8_t block = 0u;

            if (step > 8.0f) { step = 8.0f; }
            if (step < 3.0f) { step = 3.0f; }
            nx = nav_x + dwx * step;
            ny = nav_y + dwy * step;
            cur_in = Safe_InOpponentGuard(nav_x, nav_y);
            nxt_in = Safe_InOpponentGuard(nx, ny);
            if ((cur_in == 0u) && (nxt_in != 0u))
            {
                block = 1u;
            }
            else if ((cur_in != 0u) && (nxt_in != 0u)
                     && (Safe_OppCenterDist2(nx, ny) <= Safe_OppCenterDist2(nav_x, nav_y)))
            {
                block = 1u;
            }
            if (block != 0u)
            {
                Motor_Set(0, 0.0f);
                Motor_Set(1, 0.0f);
                Motor_Set(2, 0.0f);
                Motor_Set(3, 0.0f);
                HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_RESET);
                return;
            }
        }
    }

    vx_eff = vx + TRACK_STRAFE_FWD_TRIM * vy;

    wfl = vx_eff - vy - wc;
    wfr = vx_eff + vy + wc;
    wrl = vx_eff + vy - wc;
    wrr = vx_eff - vy + wc;

    if ((vy > 0.02f) || (vy < -0.02f))
    {
        float amin = fabsf(wfl);
        float a1 = fabsf(wfr);
        float a2 = fabsf(wrl);
        float a3 = fabsf(wrr);

        if (a1 < amin) { amin = a1; }
        if (a2 < amin) { amin = a2; }
        if (a3 < amin) { amin = a3; }
        if ((amin > 0.03f) && (amin < TRACK_STRAFE_MIN_DUTY))
        {
            float k = TRACK_STRAFE_MIN_DUTY / amin;
            if (k > 2.5f) { k = 2.5f; }
            wfl *= k;
            wfr *= k;
            wrl *= k;
            wrr *= k;
        }
    }

    Motor_Set(1, wfl * MOTOR_SIGN_B);   /* 左前 B */
    Motor_Set(3, wfr * MOTOR_SIGN_D);   /* 右前 D */
    Motor_Set(0, wrl * MOTOR_SIGN_A);   /* 左后 A */
    Motor_Set(2, wrr * MOTOR_SIGN_C);   /* 右后 C */
}

static void Track_Drive(float vx, float wc)
{
    Track_DriveXY(vx, 0.0f, wc);
}

static void Track_Stop(void)
{
    Track_DriveXY(0.0f, 0.0f, 0.0f);
    HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_RESET);
}

/* 实测占空比低于 20% 时轮子容易卡住不动：非零命令抬到最小占空比 */
static float Track_AxisFloor(float v)
{
    if ((v > 0.0f) && (v < TRACK_MIN_DUTY))
    {
        return TRACK_MIN_DUTY;
    }
    if ((v < 0.0f) && (v > -TRACK_MIN_DUTY))
    {
        return -TRACK_MIN_DUTY;
    }
    return v;
}

/* 每 5ms 调用：四路编码器带符号正运动学 + 陀螺仪中点航向积分。
 * 同时把记忆里的目标位置换算到当前车体系。 */
static void Track_OdoUpdate(void)
{
    int32_t d_raw[4];
    float wheel[4];
    float raw_abs_max = 0.0f;
    float vx_w;
    float vy_w;
    float dyaw;
    float yaw_prev;
    float yaw_mid;
    float scale_y;
    uint8_t i;

    if (odo_inited == 0u)
    {
        for (i = 0u; i < 4u; i++)
        {
            odo_last[i] = enc_total[i];
        }
        odo_yaw_last = gyro_yaw_deg;
        nav_yaw_deg = NAV_START_HEADING_DEG;
        odo_inited = 1u;
        return;
    }

    for (i = 0u; i < 4u; i++)
    {
        int32_t d = enc_total[i] - odo_last[i];
        int32_t ad;

        odo_last[i] = enc_total[i];
        if ((d > 300) || (d < -300))
        {
            d = 0;
        }
        d_raw[i] = d;
        ad = (d >= 0) ? d : -d;
        if ((float)ad > raw_abs_max)
        {
            raw_abs_max = (float)ad;
        }
    }

    wheel[0] = (float)d_raw[ENC_RAW_FL] * ENC_SIGN_FL * TRACK_MM_PER_TICK;
    wheel[1] = (float)d_raw[ENC_RAW_FR] * ENC_SIGN_FR * TRACK_MM_PER_TICK;
    wheel[2] = (float)d_raw[ENC_RAW_RL] * ENC_SIGN_RL * TRACK_MM_PER_TICK;
    wheel[3] = (float)d_raw[ENC_RAW_RR] * ENC_SIGN_RR * TRACK_MM_PER_TICK;

    vx_w = (wheel[0] + wheel[1] + wheel[2] + wheel[3]) * 0.25f;
    vy_w = (-wheel[0] + wheel[1] + wheel[2] - wheel[3]) * 0.25f;

    /* 兜底：横移指令下四轮在转但横移解算接近 0 时，退回平均轮速 */
    {
        float roll_abs = (fabsf(wheel[0]) + fabsf(wheel[1])
                          + fabsf(wheel[2]) + fabsf(wheel[3])) * 0.25f;

        if (((last_vy > 0.05f) || (last_vy < -0.05f))
            && (last_wc < 0.12f) && (last_wc > -0.12f)
            && (roll_abs > 0.05f)
            && (fabsf(vy_w) < 0.25f * roll_abs))
        {
            vy_w = (last_vy > 0.0f) ? roll_abs : -roll_abs;
            vx_w = 0.0f;
        }
    }

    scale_y = (vy_w >= 0.0f) ? TRACK_STRAFE_L : TRACK_STRAFE_R;
    {
        float left_mm = vy_w * scale_y;
        float skew = (vy_w >= 0.0f) ? STRAFE_SKEW_L : STRAFE_SKEW_R;

        odo_dx = -left_mm;
        odo_dy = vx_w * TRACK_FWD_SCALE - skew * vy_w;
    }

    dyaw = gyro_yaw_deg - odo_yaw_last;
    odo_yaw_last = gyro_yaw_deg;

    /* 静止判定（ZUPT）：冻结陀螺积分并在线跟踪零偏 */
    if ((raw_abs_max <= (float)GYRO_ZUPT_STILL_TICKS)
        && (gyro_rate_dps <= GYRO_ZUPT_RATE_DPS)
        && (gyro_rate_dps >= -GYRO_ZUPT_RATE_DPS))
    {
        if (odo_still_cnt < 60000u)
        {
            odo_still_cnt++;
        }
    }
    else
    {
        odo_still_cnt = 0u;
    }
    Gyro_SetStill((odo_still_cnt >= (uint16_t)(GYRO_ZUPT_STILL_MS / CTRL_PERIOD_MS)) ? 1u : 0u);

    if (mem_valid != 0u)
    {
        float rad = dyaw * 0.0174533f;
        float c = cosf(rad);
        float s = sinf(rad);
        float x = mem_x - odo_dx;
        float y = mem_y - odo_dy;

        mem_x = c * x + s * y;
        mem_y = -s * x + c * y;
    }

    /* 场地坐标推算：位移用区间首末航向中点投影（RK2） */
    yaw_prev = nav_yaw_deg;
    nav_yaw_deg = NAV_START_HEADING_DEG + gyro_yaw_deg;
    while (nav_yaw_deg >= 360.0f) { nav_yaw_deg -= 360.0f; }
    while (nav_yaw_deg < 0.0f) { nav_yaw_deg += 360.0f; }
    {
        float dyaw_nav = nav_yaw_deg - yaw_prev;

        if (dyaw_nav > 180.0f) { dyaw_nav -= 360.0f; }
        if (dyaw_nav < -180.0f) { dyaw_nav += 360.0f; }
        yaw_mid = (yaw_prev + 0.5f * dyaw_nav) * 0.0174533f;
        nav_x += odo_dy * cosf(yaw_mid) + odo_dx * sinf(yaw_mid);
        nav_y += odo_dy * sinf(yaw_mid) - odo_dx * cosf(yaw_mid);
    }
}

/* 开/闭爪包装：保证“抓之前一定开过爪”的状态可追踪 */
static void Track_ClawOpen(void)
{
    claw_ready = 1u;
    Claw_Open();
}

static void Track_ClawClose(void)
{
    claw_ready = 0u;
    Claw_Close();
}

/* 第一次开始运动时开爪一次 */
static void Track_FirstOpen(void)
{
    if (claw_opened == 0u)
    {
        claw_opened = 1u;
        Track_ClawOpen();
    }
}

/* 目标聚在一起：闭爪 -> 60% 冲撞 -> 后退 -> 停车观察 -> 开爪准备再抓 */
static void Track_Scatter(uint32_t now)
{
    if (scatter_step == 0u)
    {
        /* 先闭合夹爪再撞（已经闭合则跳过，避免重复闭爪） */
        if (claw_ready != 0u)
        {
            Track_ClawClose();
        }
        scatter_dist = 0.0f;
        scatter_goal_dist = 0.0f;
        scatter_yaw = 0.0f;
        scatter_t0 = now;
        scatter_step = 1u;
        Track_Stop();
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = 0.0f;
        track_state = 9u;
        return;
    }

    if (scatter_step == 1u)
    {
        /* 起撞前只锁定一次目标“原坐标”，之后不再重新判定目标位置，
         * 一直开到车头（0mm 点）走完到该坐标的距离为止，避免推着目标一直冲。 */
        if (scatter_goal_dist <= 0.0f)
        {
            uint8_t k;
            uint8_t j;
            uint8_t found = 0u;
            float tgx = 0.0f;
            float tgy = 0.0f;
            float bearing;

            __disable_irq();
            k = k230_box_count;
            if (k > K230_MAX_BOX)
            {
                k = K230_MAX_BOX;
            }
            for (j = 0u; j < k; j++)
            {
                float gy;
                float gx;

                if ((k230_cls[j] != 0u) && (k230_cls[j] != TRACK_BLUE_CLS))
                {
                    continue;
                }
                gy = k230_gy[j];
                gx = k230_gx[j];
                if ((gy <= 0.0f) || (gy > SCATTER_NEAR_MM))
                {
                    continue;
                }
                if ((found == 0u) || (gy < tgy))
                {
                    found = 1u;
                    tgx = gx;
                    tgy = gy;
                }
            }
            __enable_irq();

            if (found != 0u)
            {
                /* 车头走到目标原坐标后，再多冲 SCATTER_EXTRA_MM */
                scatter_goal_dist = sqrtf(tgx * tgx + tgy * tgy) + SCATTER_EXTRA_MM;
                bearing = atan2f(tgx, tgy) * 57.29578f;   /* 目标在右为正 */
                scatter_yaw = nav_yaw_deg - bearing;      /* 指向目标原坐标的全局航向 */
                while (scatter_yaw >= 360.0f) { scatter_yaw -= 360.0f; }
                while (scatter_yaw < 0.0f) { scatter_yaw += 360.0f; }
            }
            else
            {
                scatter_goal_dist = 120.0f;               /* 看不到目标就前冲一点 */
                scatter_yaw = nav_yaw_deg;
            }
        }

        if (((now - scatter_t0) >= SCATTER_MAX_MS) || (scatter_dist >= scatter_goal_dist))
        {
            scatter_dist = 0.0f;
            scatter_t0 = now;
            scatter_step = 2u;
            Track_Stop();
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            track_state = 9u;
            return;
        }

        {
            float err = scatter_yaw - nav_yaw_deg;
            float wc;

            while (err > 180.0f) { err -= 360.0f; }
            while (err < -180.0f) { err += 360.0f; }
            wc = 0.0040f * err;
            if (wc > 0.10f) { wc = 0.10f; }
            if (wc < -0.10f) { wc = -0.10f; }

            HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
            Track_DriveXY(SCATTER_DUTY, 0.0f, wc);
            last_vx = SCATTER_DUTY;
            last_vy = 0.0f;
            last_wc = wc;
        }
        scatter_dist += (odo_dy > 0.0f) ? odo_dy : 0.0f;
        track_state = 9u;
        return;
    }

    if (scatter_step == 2u)
    {
        /* 撞完：停车等一帧新数据，立刻判定：
         *   有落单绿目标 -> 去抓；
         *   有目标但没落单 -> 继续撞；
         *   没目标 -> 退出撞散，交给盲走分支原地旋转搜索。
         */
        uint8_t k;
        uint8_t j;
        uint8_t any = 0u;
        uint8_t iso_green = 0u;

        Track_Stop();
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = 0.0f;
        track_state = 9u;

        if ((now - scatter_t0) < SCATTER_SETTLE_MS)
        {
            return;
        }

        __disable_irq();
        k = k230_box_count;
        if (k > K230_MAX_BOX)
        {
            k = K230_MAX_BOX;
        }
        for (j = 0u; j < k; j++)
        {
            if (k230_cls[j] == 0u)
            {
                any = 1u;
                if (Track_IsIsolated(j, k) != 0u)
                {
                    iso_green = 1u;
                }
            }
            else if (k230_cls[j] == TRACK_BLUE_CLS)
            {
                any = 1u;
            }
        }
        __enable_irq();

        if (iso_green != 0u)
        {
            /* 有落单的绿目标：结束撞散，去抓它（抓前保持开爪） */
            scatter_step = 0u;
            scatter_cool_ms = now;
            track_mode = TMODE_NORMAL;
            lock_valid = 0u;
            lock_ms = now - TRACK_LOCK_LOST_MS;
            track_contact_cnt = 0u;
            Track_ClawOpen();
            track_state = 1u;
        }
        else if (any != 0u)
        {
            /* 还有目标但都没落单：立刻继续撞 */
            scatter_step = 0u;
            scatter_t0 = now;
            scatter_dist = 0.0f;
            track_state = 9u;
        }
        else
        {
            /* 视野里没有目标：清记忆，退出撞散，交给盲走分支原地旋转搜索 */
            scatter_step = 0u;
            scatter_cool_ms = now;
            mem_valid = 0u;
            track_mode = TMODE_NORMAL;
            track_contact_cnt = 0u;
            track_state = 10u;
        }
        return;
    }
}

/* 规划横向对准位置：让绿色尽量居中、同时把所有可能进爪的蓝色推到抓取范围外。
 * 输入为当前绿方块的车体坐标；返回期望的绿方块横向位置（右正，mm）。
 * grab_ok = 0 表示几何上无法避开（蓝色与绿色横向重叠太多），此时不要闭爪。
 */
static float Track_PlanOffset(float gx_g, float gy_g, uint8_t n)
{
    float lo = -(Claw_InHalf() - TRACK_ALIGN_TOL_MM);
    float hi =  (Claw_InHalf() - TRACK_ALIGN_TOL_MM);
    /* 蓝色中心离绿色中心超过“闭爪边缘半宽 + 方块半边长”就一定不会被夹住 */
    float need = Claw_GrabHalf() + TRACK_CUBE_HALF_MM + TRACK_GRAB_SAFE_MM
                 + 4.0f * (float)misgrab_cnt;
    uint8_t i;

    grab_ok = 1u;

    for (i = 0u; i < n; i++)
    {
        float gy_b;
        float d;

        if (k230_cls[i] != TRACK_BLUE_CLS)
        {
            continue;
        }
        gy_b = k230_gy[i];
        /* 只考虑“闭爪时可能也在爪内”的蓝色：比绿色近或相差不多 */
        if ((gy_b <= 0.0f) || (gy_b > (gy_g + 40.0f)) || (gy_b > 170.0f))
        {
            continue;
        }

        d = k230_gx[i] - gx_g;      /* 蓝色相对绿色的横向偏移（右正） */
        if (d > 0.0f)               /* 蓝在绿右侧：需要 Xg > need - d */
        {
            if ((need - d) > lo)
            {
                lo = need - d;
            }
        }
        else if (d < 0.0f)          /* 蓝在绿左侧：需要 Xg < -need - d */
        {
            if ((-need - d) < hi)
            {
                hi = -need - d;
            }
        }
        else                        /* 完全重叠：无解 */
        {
            grab_ok = 0u;
        }
    }

    if (lo > hi)
    {
        grab_ok = 0u;
    }
    if (grab_ok == 0u)
    {
        return 0.0f;
    }

    if (lo > 0.0f)
    {
        return lo;
    }
    if (hi < 0.0f)
    {
        return hi;
    }
    return 0.0f;
}

/* 抓到绿色目标后：先到预点并转向安全区边，再切 CSI1 获取目标安全区坐标，
 * 之后仅靠陀螺仪/编码器推算：左右平移对齐 X -> 15% 前进到区域坐标 ->
 * 额外 15% 前进 3s -> 永久停车并张爪一次。
 * 初始坐标/航向由 MATCH_START_POINT 选择，路径由 MATCH_TEAM_BLUE 选择：
 *   红区：(1500,700) -> 原地转 -90° 朝 (1500,0)，送红色安全区左区（类别 6）；
 *   蓝区：(1500,2300) -> 原地转 +90° 朝 (1500,3000)，送蓝色安全区左区（类别 4）。
 */
/* ================= 聚团判定与待抓取组/目标选择（新逻辑） ================= */
#define GRP_MAX_TARGETS       8u
#define GRP_CLUSTER_MM        60.0f   /* 聚团判定半径：<=60mm 连边，>60mm 落单 */
#define GRP_STAGE_DIST_MM     95.0f   /* 绕行到连线/高延长线上的停车距离 */
#define GRP_APPROACH_DUTY     0.40f   /* 接近导航目标 / 绕行占空比 */
#define GRP_CRASH_DUTY        0.60f   /* 冲撞占空比 */
#define GRP_REVERSE_DUTY      0.40f   /* 冲撞后倒车占空比 */
#define GRP_DIST_TOL_MM       8.0f    /* 到绕行路径点判定容差 */
#define GRP_ANGLE_TOL_DEG     2.0f    /* 车头对准容差：2° */

/* 组类别 */
#define GCAT_NONE      0u
#define GCAT_ISO       1u    /* 落单目标 */
#define GCAT_L2        2u    /* 轻度聚团组_2 */
#define GCAT_L1        3u    /* 轻度聚团组_1 */
#define GCAT_L0        4u    /* 轻度聚团组_0（不可选） */
#define GCAT_M3        5u    /* 中度聚团组_3 */
#define GCAT_M2        6u    /* 中度聚团组_2 */
#define GCAT_M1        7u    /* 中度聚团组_1 */
#define GCAT_M0        8u    /* 中度聚团组_0（不可选） */
#define GCAT_HEAVY     9u    /* 重度聚团组（仅用于冲撞） */

/* 状态机 */
#define GSTATE_SELECT        0u
#define GSTATE_ALIGN         1u
#define GSTATE_APPROACH200   2u
#define GSTATE_STOP200       3u
#define GSTATE_APPROACH100   4u
#define GSTATE_STOP100       5u
#define GSTATE_POSE_WP       6u
#define GSTATE_POSE_STAGE    7u
#define GSTATE_POSE_ROT      8u
#define GSTATE_CRASH_ALIGN   9u
#define GSTATE_CRASH_FWD    10u
#define GSTATE_CRASH_STOP   11u
#define GSTATE_CRASH_BACK   12u

typedef struct
{
    uint8_t n;
    uint8_t cls[GRP_MAX_TARGETS];
    float   wx[GRP_MAX_TARGETS];
    float   wy[GRP_MAX_TARGETS];
    float   dist[GRP_MAX_TARGETS];
} GroupSnap;

static GroupSnap group_snap;
static uint8_t  group_state = GSTATE_SELECT;
static uint8_t  group_category = GCAT_NONE;
static float    group_nav_wx;
static float    group_nav_wy;
static uint8_t  group_nav_cls;
static uint32_t group_t0;
static float    group_stage_x;
static float    group_stage_y;
static float    group_stage_yaw;
static float    group_wp_x;
static float    group_wp_y;
static uint8_t  group_use_wp;
static uint8_t  group_grab_cls;
static float    group_grab_wx;
static float    group_grab_wy;
static volatile uint8_t group_grab_active;   /* 1 = 已对准，交给原抓取流程 */
static uint8_t  group_grabbed_cls = 0xFFu;  /* 最近一次送入安全区的目标类别 */
static uint8_t  green_delivered;            /* 累计送回安全区的绿色数量 */
static uint8_t  grabbable_phase2;           /* 1 = 已送满3个绿色，黑/橙也可抓 */
static float    crash_target_wx;
static float    crash_target_wy;
static float    crash_start_x;
static float    crash_start_y;
static float    crash_goal_dist;
static float    crash_forward;
static float    crash_yaw;
static float    crash_back_dist;
static float    crash_back_target;
static uint32_t crash_t0;

/* 编码器停滞检测与脱困：超过10s四轮编码器完全不动 -> 终止任务 -> 前往(1000,1000) */
#define STALL_TIMEOUT_MS      10000u
#define RECOVER_X_MM          1000.0f
#define RECOVER_Y_MM          1000.0f
#define RECOVER_TOL_MM        10.0f
#define RECOVER_DUTY          0.40f
static uint8_t  stall_inited;
static int32_t  stall_prev_enc[4];
static uint32_t stall_last_move_ms;
static uint8_t  recover_active;

static void Track_NavToZone(void)
{
    float dx = NAV_PRE_X_MM - nav_x;
    float dy = NAV_PRE_Y_MM - nav_y;
    float dist = sqrtf(dx * dx + dy * dy);
    float target_yaw;
    float err;
    float wc;
    float vx;
    float wcm;
    uint8_t n;
    uint8_t i;
    uint8_t blue_seen = 0u;
    float blue_x = 0.0f;
    float blue_y = 0.0f;

    /* 视觉：前方蓝色障碍（仅去预点途中避让）。
     * 从 CSI0 切到 CSI1 期间没有新帧，避免拿上一帧 CSI0 残留数据误触发避让。 */
    if (!((k230_cam == 0u) && (k230_req_csi1 != 0u)))
    {
        __disable_irq();
        n = k230_box_count;
        if (n > K230_MAX_BOX)
        {
            n = K230_MAX_BOX;
        }
        for (i = 0u; i < n; i++)
        {
            if (k230_cls[i] == TRACK_BLUE_CLS)
            {
                float gy = k230_gy[i];
                float gx = k230_gx[i];

                if ((gy > 20.0f) && (gy <= 260.0f) && (gx >= -85.0f) && (gx <= 85.0f))
                {
                    if ((blue_seen == 0u) || (gy < blue_y))
                    {
                        blue_seen = 1u;
                        blue_x = gx;
                        blue_y = gy;
                    }
                }
            }
        }
        __enable_irq();
    }

    if (nav_phase == 0u)
    {
        nav_phase = 1u;
        nav_zone_ready = 0u;
        /* 抓取完成、开始前往预点 (1500,700) 时，同时启动 CSI1 切换请求；
         * K230 先关闭 CSI0 再打开 CSI1，切换过程与前往预点、原地转向并行。 */
        k230_req_csi1 = 1u;
    }

    /* 返回途中（到达预点并转向之前）若 CSI1 同一帧同时看到安全区左区和右区：
     * 立即停车并取安全区坐标，跳过预点，直接转入转向/对齐/前进流程。 */
    if ((nav_zone_ready == 0u) && (nav_phase <= 2u))
    {
        uint8_t has_left = 0u;
        uint8_t has_right = 0u;
        uint8_t zone_found = 0u;
        float best_zone_y = 1000000.0f;
        float zone_gx = 0.0f;
        float zone_gy = 0.0f;

        __disable_irq();
        if (k230_cam == 1u)
        {
            n = k230_box_count;
            if (n > K230_MAX_BOX)
            {
                n = K230_MAX_BOX;
            }
            for (i = 0u; i < n; i++)
            {
                if (k230_cls[i] == NAV_ZONE_LEFT_CLS)
                {
                    has_left = 1u;
                }
                if (k230_cls[i] == NAV_ZONE_RIGHT_CLS)
                {
                    has_right = 1u;
                }
                if (k230_cls[i] == NAV_ZONE_CLS)
                {
                    float gy = k230_gy[i];

                    if ((gy > 0.0f) && (gy <= 2500.0f) && (gy < best_zone_y))
                    {
                        best_zone_y = gy;
                        zone_gx = k230_gx[i];
                        zone_gy = gy;
                        zone_found = 1u;
                    }
                }
            }
        }
        __enable_irq();

        if ((has_left != 0u) && (has_right != 0u) && (zone_found != 0u))
        {
            float rad = nav_yaw_deg * 0.0174533f;

            nav_zone_x = nav_x + zone_gy * cosf(rad) + zone_gx * sinf(rad);
            nav_zone_y = nav_y + zone_gy * sinf(rad) - zone_gx * cosf(rad);
            nav_zone_ready = 1u;
            nav_avoid_dist = 0.0f;
            Track_Stop();
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            if (nav_phase != 2u)
            {
                nav_phase = 2u;     /* 停车取坐标后，原地转向安全区朝向 */
            }
            track_state = 8u;
            return;
        }
    }

    /* 蓝色挡路：先横向让开 NAV_AVOID_MM（场地坐标照常推算） */
    if (nav_avoid_dist > 0.0f)
    {
        if (nav_avoid_dist >= NAV_AVOID_MM)
        {
            nav_avoid_dist = 0.0f;
        }
        else
        {
            float vy = (nav_avoid_side == 0u) ? TRACK_AVOID_DUTY : -TRACK_AVOID_DUTY;

            HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
            Track_DriveXY(0.0f, vy, 0.0f);
            last_vx = 0.0f;
            last_vy = vy;
            last_wc = 0.0f;
            nav_avoid_dist += (odo_dx < 0.0f) ? -odo_dx : odo_dx;
            track_state = 8u;
            return;
        }
    }
    else if ((blue_seen != 0u) && (nav_phase == 1u))
    {
        nav_avoid_side = (blue_x > 0.0f) ? 0u : 1u;   /* 障碍偏右 -> 向左让 */
        nav_avoid_dist = 0.01f;
        Track_Stop();
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = 0.0f;
        track_state = 8u;
        return;
    }

    if (nav_phase == 1u)
    {
        /* 先去对应安全区的预点 */
        if (dist <= NAV_ARRIVE_MM)
        {
            nav_phase = 2u;
            /* 切换请求在开始前往预点时已启动；这里保持请求直到阶段 3 取到坐标 */
            k230_req_csi1 = 1u;
            Track_Stop();
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            track_state = 8u;
            return;
        }

        target_yaw = atan2f(dy, dx) * 57.29578f;
        err = target_yaw - nav_yaw_deg;
        while (err > 180.0f) { err -= 360.0f; }
        while (err < -180.0f) { err += 360.0f; }

        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        if (fabsf(err) > 12.0f)
        {
            /* 偏得多：原地转向对准航向 */
            wc = NAV_K_HEAD * err;
            if (wc > 0.35f) { wc = 0.35f; }
            if (wc < -0.35f) { wc = -0.35f; }
            wc = Track_AxisFloor(wc);
            Track_DriveXY(0.0f, 0.0f, wc);
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = wc;
        }
        else
        {
            /* 远距离 40%，靠近预点降到 15% */
            vx = (dist > NAV_NEAR_MM) ? NAV_CRUISE_DUTY : NAV_FINAL_DUTY;
            wc = NAV_K_HEAD * err;
            if (wc > NAV_STEER_MAX) { wc = NAV_STEER_MAX; }
            if (wc < -NAV_STEER_MAX) { wc = -NAV_STEER_MAX; }
            wcm = (wc < 0.0f) ? -wc : wc;
            Track_DriveXY(vx + wcm, 0.0f, wc);
            last_vx = vx + wcm;
            last_vy = 0.0f;
            last_wc = wc;
        }
        track_state = 8u;
        return;
    }

    if (nav_phase == 2u)
    {
        /* 原地转到对应安全区的朝向（垂直场地边、朝场外）；
         * 前往预点时已启动 CSI1 切换请求，切换与行进/转向并行 */
        k230_req_csi1 = 1u;
        err = NAV_ZONE_HEADING_DEG - nav_yaw_deg;
        while (err > 180.0f) { err -= 360.0f; }
        while (err < -180.0f) { err += 360.0f; }

        if (fabsf(err) <= NAV_TURN_TOL_DEG)
        {
            /* 已提前取到安全区坐标则直接进入对齐，否则停车等待 CSI1 取坐标 */
            nav_phase = (nav_zone_ready != 0u) ? 4u : 3u;
            if (nav_zone_ready != 0u)
            {
                k230_req_csi1 = 0u;
            }
            Track_Stop();
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            track_state = 8u;
            return;
        }

        wc = NAV_K_HEAD * err;
        if (wc > 0.35f) { wc = 0.35f; }
        if (wc < -0.35f) { wc = -0.35f; }
        wc = Track_AxisFloor(wc);
        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        Track_DriveXY(0.0f, 0.0f, wc);
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = wc;
        track_state = 8u;
        return;
    }

    /* nav_phase == 3：停车等待 K230 切到 CSI1，并取目标安全区框下边中点的地面坐标。 */
    if (nav_phase == 3u)
    {
        uint8_t found = 0u;
        float best_y = 1000000.0f;
        float zx = 0.0f;
        float zy = 0.0f;

        k230_req_csi1 = 1u;

        __disable_irq();
        if (k230_cam == 1u)
        {
            n = k230_box_count;
            if (n > K230_MAX_BOX)
            {
                n = K230_MAX_BOX;
            }
            for (i = 0u; i < n; i++)
            {
                if (k230_cls[i] == NAV_ZONE_CLS)
                {
                    float gy = k230_gy[i];

                    if ((gy > 0.0f) && (gy <= 2500.0f) && (gy < best_y))
                    {
                        best_y = gy;
                        zx = k230_gx[i];
                        zy = gy;
                        found = 1u;
                    }
                }
            }
        }
        __enable_irq();

        if (found != 0u)
        {
            /* 车体系地面坐标 (X 右正, Y 前正) 转场地世界坐标 */
            float rad = nav_yaw_deg * 0.0174533f;

            nav_zone_x = nav_x + zy * cosf(rad) + zx * sinf(rad);
            nav_zone_y = nav_y + zy * sinf(rad) - zx * cosf(rad);
            nav_zone_ready = 1u;
            k230_req_csi1 = 0u;
            nav_phase = 4u;
            Track_Stop();
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            track_state = 8u;
            return;
        }

        Track_Stop();
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = 0.0f;
        track_state = 8u;
        return;
    }

    /* nav_phase == 4：保持车头朝向，左右平移使小车 X 与目标安全区 X 一致。 */
    if (nav_phase == 4u)
    {
        float ex = nav_zone_x - nav_x;
        float errh = NAV_ZONE_HEADING_DEG - nav_yaw_deg;
        float vy;

        while (errh > 180.0f) { errh -= 360.0f; }
        while (errh < -180.0f) { errh += 360.0f; }

        if (fabsf(ex) <= NAV_ALIGN_X_TOL_MM)
        {
            nav_phase = 5u;
            Track_Stop();
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            track_state = 8u;
            return;
        }

        vy = NAV_STRAFE_SIGN * 0.006f * ex;
        if (vy > 0.22f) { vy = 0.22f; }
        if (vy < -0.22f) { vy = -0.22f; }
        vy = Track_AxisFloor(vy);

        wc = 0.0040f * errh;
        if (wc > 0.06f) { wc = 0.06f; }
        if (wc < -0.06f) { wc = -0.06f; }

        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        Track_DriveXY(0.0f, vy, wc);
        last_vx = 0.0f;
        last_vy = vy;
        last_wc = wc;
        track_state = 8u;
        return;
    }

    /* nav_phase == 5：保持朝向，以 15% 占空比前进到目标安全区坐标。 */
    if (nav_phase == 5u)
    {
        float errh = NAV_ZONE_HEADING_DEG - nav_yaw_deg;

        while (errh > 180.0f) { errh -= 360.0f; }
        while (errh < -180.0f) { errh += 360.0f; }

        if (((nav_y - nav_zone_y) * NAV_ENTRY_DIR) >= (-NAV_ARRIVE_Y_TOL_MM))
        {
            nav_phase = 6u;
            nav_extra_t0 = HAL_GetTick();
            Track_Stop();
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            track_state = 8u;
            return;
        }

        wc = 0.0040f * errh;
        if (wc > 0.06f) { wc = 0.06f; }
        if (wc < -0.06f) { wc = -0.06f; }

        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        Track_DriveXY(NAV_FINAL_DUTY, 0.0f, wc);
        last_vx = NAV_FINAL_DUTY;
        last_vy = 0.0f;
        last_wc = wc;
        track_state = 8u;
        return;
    }

    /* nav_phase == 6：到达区域坐标后额外以 15% 占空比前进 3s，然后永久停车并张爪一次。 */
    if (nav_phase == 6u)
    {
        float errh = NAV_ZONE_HEADING_DEG - nav_yaw_deg;

        if ((HAL_GetTick() - nav_extra_t0) >= NAV_EXTRA_FWD_MS)
        {
            Track_Stop();
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            Track_ClawOpen();               /* 到安全区松开夹爪 */
            if ((group_grabbed_cls == 0u) && (green_delivered < 3u))
            {
                green_delivered++;
            }
            if (green_delivered >= 3u)
            {
                grabbable_phase2 = 1u;      /* 3个绿色已送回：黑/橙也变为可抓取 */
            }
            group_grabbed_cls = 0xFFu;
            /* 不永久停车：清理抓取/导航状态，回到聚团判定重新选择 */
            track_done = 0u;
            grab_phase = 0u;
            nav_phase = 0u;
            nav_avoid_dist = 0.0f;
            nav_zone_x = 0.0f;
            nav_zone_y = 0.0f;
            nav_zone_ready = 0u;
            grab_step = 0u;
            grab_tries = 0u;
            grab_act = 0u;
            push_phase = 0u;
            lock_valid = 0u;
            mem_valid = 0u;
            track_mode = TMODE_NORMAL;
            track_contact_cnt = 0u;
            align_active = 0u;
            claw_preopened = 0u;
            group_grab_active = 0u;
            group_state = GSTATE_SELECT;
            group_t0 = HAL_GetTick();
            track_state = 1u;
            k230_req_csi1 = 1u;
            k230_req_csi0 = 0u;
            return;
        }

        while (errh > 180.0f) { errh -= 360.0f; }
        while (errh < -180.0f) { errh += 360.0f; }
        wc = 0.0040f * errh;
        if (wc > 0.06f) { wc = 0.06f; }
        if (wc < -0.06f) { wc = -0.06f; }

        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        Track_DriveXY(NAV_FINAL_DUTY, 0.0f, wc);
        last_vx = NAV_FINAL_DUTY;
        last_vy = 0.0f;
        last_wc = wc;
        track_state = 8u;
        return;
    }
}

/* 当前帧里是否有蓝色贴到爪子（开爪轮廓再向外放 8mm，比抓取判定更宽） */
static uint8_t Track_BlueInClaw(void)
{
    uint8_t k;
    uint8_t j;
    uint8_t found = 0u;

    __disable_irq();
    k = k230_box_count;
    if (k > K230_MAX_BOX)
    {
        k = K230_MAX_BOX;
    }
    for (j = 0u; j < k; j++)
    {
        if (k230_cls[j] != TRACK_BLUE_CLS)
        {
            continue;
        }
        if ((k230_gy[j] > 0.0f)
            && (Claw_InPoly(claw_poly_open, k230_gx[j], k230_gy[j], -CLAW_PRIO_MARGIN_MM) != 0u))
        {
            found = 1u;
            break;
        }
    }
    __enable_irq();
    return found;
}

/* 闭爪爪内（会被夹住的范围）的绿色数量 */
static uint8_t Track_GreenInClawCount(void)
{
    uint8_t k;
    uint8_t j;
    uint8_t cnt = 0u;

    __disable_irq();
    k = k230_box_count;
    if (k > K230_MAX_BOX)
    {
        k = K230_MAX_BOX;
    }
    for (j = 0u; j < k; j++)
    {
        if (k230_cls[j] != 0u)
        {
            continue;
        }
        if ((k230_gy[j] > 0.0f)
            && (Claw_InPoly(claw_poly_closed, k230_gx[j], k230_gy[j], -CLAW_CLOSED_EXPAND_MM) != 0u))
        {
            cnt++;
        }
    }
    __enable_irq();
    return cnt;
}

/* 目标 i 是否“落单”：附近没有其它绿色/蓝色目标（距离 < SCATTER_CLUSTER_MM）。
 * 必须在关中断的状态下调用（直接读 k230_* 数组）。
 */
static uint8_t Track_IsIsolated(uint8_t idx, uint8_t n)
{
    uint8_t j;

    for (j = 0u; j < n; j++)
    {
        float dx;
        float dy;

        if (j == idx)
        {
            continue;
        }
        if ((k230_cls[j] != 0u) && (k230_cls[j] != TRACK_BLUE_CLS))
        {
            continue;
        }
        dx = k230_gx[j] - k230_gx[idx];
        dy = k230_gy[j] - k230_gy[idx];
        if ((dx * dx + dy * dy) <= (SCATTER_CLUSTER_MM * SCATTER_CLUSTER_MM))
        {
            return 0u;
        }
    }
    return 1u;
}

static float Group_Norm180(float a)
{
    while (a > 180.0f) { a -= 360.0f; }
    while (a < -180.0f) { a += 360.0f; }
    return a;
}

static uint8_t Group_IsGrabbable(uint8_t cls)
{
    if (cls > 3u)
    {
        return 0u;
    }
    if (cls == 3u)
    {
        return 0u;
    }
    if (grabbable_phase2 != 0u)
    {
        return (cls <= 2u) ? 1u : 0u;
    }
    return (cls == 0u) ? 1u : 0u;
}

static void Group_Capture(void)
{
    uint8_t i;
    uint8_t k;
    float rad = nav_yaw_deg * 0.0174533f;
    float cr = cosf(rad);
    float sr = sinf(rad);

    __disable_irq();
    k = k230_box_count;
    if (k > K230_MAX_BOX)
    {
        k = K230_MAX_BOX;
    }
    group_snap.n = 0u;
    for (i = 0u; i < k; i++)
    {
        uint8_t cls = k230_cls[i];
        float gx = k230_gx[i];
        float gy = k230_gy[i];
        float wx;
        float wy;

        if ((cls > 3u) || (gy <= 0.0f))
        {
            continue;
        }
        wx = nav_x + gy * cr + gx * sr;
        wy = nav_y + gy * sr - gx * cr;
        /* 限制②：红/蓝安全区内的目标不得作为待抓取目标，也不参与聚团判定 */
        if (Safe_TargetInSafeZone(wx, wy) != 0u)
        {
            continue;
        }
        group_snap.cls[group_snap.n] = cls;
        group_snap.wx[group_snap.n] = wx;
        group_snap.wy[group_snap.n] = wy;
        group_snap.dist[group_snap.n] = sqrtf((wx - nav_x) * (wx - nav_x)
                                             + (wy - nav_y) * (wy - nav_y));
        group_snap.n++;
        if (group_snap.n >= GRP_MAX_TARGETS)
        {
            break;
        }
    }
    __enable_irq();
}

static uint8_t Group_Linked(uint8_t a, uint8_t b)
{
    float dx = group_snap.wx[a] - group_snap.wx[b];
    float dy = group_snap.wy[a] - group_snap.wy[b];
    return ((dx * dx + dy * dy) <= (GRP_CLUSTER_MM * GRP_CLUSTER_MM)) ? 1u : 0u;
}

/* 从 start 出发求同一聚团网络（连通分量） */
static uint8_t Group_Component(uint8_t start, uint8_t members[GRP_MAX_TARGETS])
{
    uint8_t in_comp[GRP_MAX_TARGETS];
    uint8_t cnt = 0u;
    uint8_t i;
    uint8_t changed;

    for (i = 0u; i < group_snap.n; i++)
    {
        in_comp[i] = 0u;
    }
    if (start >= group_snap.n)
    {
        return 0u;
    }
    in_comp[start] = 1u;
    members[cnt++] = start;
    changed = 1u;
    while (changed != 0u)
    {
        changed = 0u;
        for (i = 0u; i < group_snap.n; i++)
        {
            uint8_t j;
            uint8_t hit = 0u;

            if (in_comp[i] != 0u)
            {
                continue;
            }
            for (j = 0u; j < cnt; j++)
            {
                if (Group_Linked(i, members[j]) != 0u)
                {
                    hit = 1u;
                    break;
                }
            }
            if (hit != 0u)
            {
                in_comp[i] = 1u;
                members[cnt++] = i;
                changed = 1u;
            }
        }
    }
    return cnt;
}

static uint8_t Group_Classify(const uint8_t members[], uint8_t cnt, uint8_t *grab_cnt)
{
    uint8_t i;
    uint8_t g = 0u;

    for (i = 0u; i < cnt; i++)
    {
        if (Group_IsGrabbable(group_snap.cls[members[i]]) != 0u)
        {
            g++;
        }
    }
    if (grab_cnt != 0)
    {
        *grab_cnt = g;
    }
    if (cnt == 1u)
    {
        return (g != 0u) ? GCAT_ISO : GCAT_NONE;
    }
    if (cnt == 2u)
    {
        if (g == 2u) { return GCAT_L2; }
        if (g == 1u) { return GCAT_L1; }
        return GCAT_L0;
    }
    if (cnt == 3u)
    {
        if (g == 3u) { return GCAT_M3; }
        if (g == 2u) { return GCAT_M2; }
        if (g == 1u) { return GCAT_M1; }
        return GCAT_M0;
    }
    return GCAT_HEAVY;
}

static uint8_t Group_NavSelectable(uint8_t cat)
{
    return (cat == GCAT_ISO || cat == GCAT_L2 || cat == GCAT_L1
            || cat == GCAT_M3 || cat == GCAT_M2 || cat == GCAT_M1) ? 1u : 0u;
}

/* 原地转向使车头对准世界点 (tx,ty)；误差<=2° 返回 1 */
static uint8_t Group_RotateToPoint(float tx, float ty)
{
    float dx = tx - nav_x;
    float dy = ty - nav_y;
    float yaw = atan2f(dy, dx) * 57.29578f;
    float err = Group_Norm180(yaw - nav_yaw_deg);
    float wc;

    if (fabsf(err) <= GRP_ANGLE_TOL_DEG)
    {
        Track_Stop();
        last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
        return 1u;
    }
    wc = 0.0060f * err;
    if (wc > 0.35f) { wc = 0.35f; }
    if (wc < -0.35f) { wc = -0.35f; }
    wc = Track_AxisFloor(wc);
    HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
    Track_DriveXY(0.0f, 0.0f, wc);
    last_vx = 0.0f; last_vy = 0.0f; last_wc = wc;
    track_state = 2u;
    return 0u;
}

/* 转向后以 40% 占空比前进到世界点（用于 200/100mm 接近与绕行路径点） */
static void Group_DriveToward(float tx, float ty, float duty, uint32_t now)
{
    float dx = tx - nav_x;
    float dy = ty - nav_y;
    float yaw = atan2f(dy, dx) * 57.29578f;
    float err = Group_Norm180(yaw - nav_yaw_deg);
    float wc;

    if (fabsf(err) > GRP_ANGLE_TOL_DEG)
    {
        wc = 0.0060f * err;
        if (wc > 0.35f) { wc = 0.35f; }
        if (wc < -0.35f) { wc = -0.35f; }
        wc = Track_AxisFloor(wc);
        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        Track_DriveXY(0.0f, 0.0f, wc);
        last_vx = 0.0f; last_vy = 0.0f; last_wc = wc;
    }
    else
    {
        wc = 0.0040f * err;
        if (wc > 0.08f) { wc = 0.08f; }
        if (wc < -0.08f) { wc = -0.08f; }
        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        Track_DriveXY(duty, 0.0f, wc);
        last_vx = duty; last_vy = 0.0f; last_wc = wc;
    }
    (void)now;
    track_state = 3u;
}

static uint8_t Group_GoToPoint(float tx, float ty, float tol);

/* 选取待抓取组 / 待抓取目标 / 冲撞目标 */
static void Group_Select(void)
{
    uint8_t visited[GRP_MAX_TARGETS];
    uint8_t i;
    uint8_t best_prio = 99u;
    float   best_dist = 1.0e9f;
    uint8_t best_idx = 0xFFu;
    uint8_t best_cat = GCAT_NONE;
    uint8_t heavy_idx = 0xFFu;
    float   heavy_ratio = -1.0f;
    float   heavy_dist = 1.0e9f;
    uint8_t heavy_crash = 0xFFu;

    k230_req_csi1 = 1u;
    k230_req_csi0 = 0u;
    if (k230_cam != 1u)
    {
        Track_Stop();
        last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
        return;
    }
    Group_Capture();
    if (group_snap.n == 0u)
    {
        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        Track_DriveXY(0.0f, 0.0f, TRACK_SEARCH_DUTY);
        last_vx = 0.0f; last_vy = 0.0f; last_wc = TRACK_SEARCH_DUTY;
        track_state = 10u;
        return;
    }
    for (i = 0u; i < group_snap.n; i++)
    {
        visited[i] = 0u;
    }
    for (i = 0u; i < group_snap.n; i++)
    {
        uint8_t members[GRP_MAX_TARGETS];
        uint8_t cnt;
        uint8_t gcnt;
        uint8_t cat;
        uint8_t j;
        uint8_t nearest = 0xFFu;
        uint8_t nearest_grab = 0xFFu;
        float nearest_d = 1.0e9f;
        float nearest_grab_d = 1.0e9f;
        uint8_t prio = 99u;

        if (visited[i] != 0u)
        {
            continue;
        }
        cnt = Group_Component(i, members);
        for (j = 0u; j < cnt; j++)
        {
            visited[members[j]] = 1u;
        }
        cat = Group_Classify(members, cnt, &gcnt);
        for (j = 0u; j < cnt; j++)
        {
            uint8_t mi = members[j];
            if (group_snap.dist[mi] < nearest_d)
            {
                nearest_d = group_snap.dist[mi];
                nearest = mi;
            }
            if ((Group_IsGrabbable(group_snap.cls[mi]) != 0u)
                && (group_snap.dist[mi] < nearest_grab_d))
            {
                nearest_grab_d = group_snap.dist[mi];
                nearest_grab = mi;
            }
        }
        if (cat == GCAT_HEAVY)
        {
            float ratio;
            if (gcnt == 0u)
            {
                continue;
            }
            ratio = (float)gcnt / (float)cnt;
            if ((ratio > heavy_ratio)
                || ((ratio == heavy_ratio) && (nearest_d < heavy_dist)))
            {
                heavy_ratio = ratio;
                heavy_dist = nearest_d;
                heavy_idx = nearest_grab;
            }
            continue;
        }
        if (cat == GCAT_ISO) { prio = 1u; }
        else if (cat == GCAT_L2) { prio = 2u; }
        else if (cat == GCAT_L1) { prio = 3u; }
        else if (cat == GCAT_M3) { prio = 4u; }
        else if (cat == GCAT_M2) { prio = 5u; }
        else if (cat == GCAT_M1) { prio = 6u; }
        else { continue; }

        if ((prio < best_prio) || ((prio == best_prio) && (nearest_d < best_dist)))
        {
            best_prio = prio;
            best_dist = nearest_d;
            best_idx = nearest;
            best_cat = cat;
        }
    }

    if (best_idx != 0xFFu)
    {
        group_category = best_cat;
        group_nav_wx = group_snap.wx[best_idx];
        group_nav_wy = group_snap.wy[best_idx];
        group_nav_cls = group_snap.cls[best_idx];
        group_state = GSTATE_ALIGN;
        Track_Stop();
        last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
        return;
    }
    if (heavy_idx != 0xFFu)
    {
        /* 无可选轻/中度组：选可抓取占比最高的重度聚团组，进行冲撞 */
        crash_target_wx = group_snap.wx[heavy_idx];
        crash_target_wy = group_snap.wy[heavy_idx];
        Track_ClawClose();          /* 冲撞前先执行一次闭爪 */
        Track_Stop();
        last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
        group_state = GSTATE_CRASH_ALIGN;
        return;
    }
    /* 没有可抓取目标：原地旋转寻找 */
    HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
    Track_DriveXY(0.0f, 0.0f, TRACK_SEARCH_DUTY);
    last_vx = 0.0f; last_vy = 0.0f; last_wc = TRACK_SEARCH_DUTY;
    track_state = 10u;
}

/* 200mm 停车后重新判定导航目标所在组类别；失败返回 0 */
static uint8_t Group_Reevaluate(float nav_wx, float nav_wy, uint8_t *matched_idx)
{
    uint8_t i;
    uint8_t near_i = 0xFFu;
    float near_d = 1.0e9f;
    uint8_t members[GRP_MAX_TARGETS];
    uint8_t cnt;
    uint8_t gcnt;
    uint8_t cat;

    Group_Capture();
    if (group_snap.n == 0u)
    {
        return 0u;
    }
    for (i = 0u; i < group_snap.n; i++)
    {
        float dx = group_snap.wx[i] - nav_wx;
        float dy = group_snap.wy[i] - nav_wy;
        float d = dx * dx + dy * dy;
        if (d < near_d)
        {
            near_d = d;
            near_i = i;
        }
    }
    if ((near_i == 0xFFu) || (near_d > (150.0f * 150.0f)))
    {
        return 0u;
    }
    cnt = Group_Component(near_i, members);
    if (cnt == 0u)
    {
        return 0u;
    }
    cat = Group_Classify(members, cnt, &gcnt);
    if (matched_idx != 0)
    {
        *matched_idx = near_i;
    }
    group_category = cat;
    group_nav_wx = group_snap.wx[near_i];
    group_nav_wy = group_snap.wy[near_i];
    group_nav_cls = group_snap.cls[near_i];
    return 1u;
}

/* 在 CSI0 近距离画面中，按 200mm 停车时记录的组类别选待抓取目标并计算绕行位姿 */
static uint8_t Group_PlanGrab(void)
{
    uint8_t i;
    uint8_t near_i = 0xFFu;
    float near_d = 1.0e9f;
    uint8_t members[GRP_MAX_TARGETS];
    uint8_t cnt;
    uint8_t gcnt;
    uint8_t j;
    uint8_t grab_i = 0xFFu;
    float grab_d = 1.0e9f;

    Group_Capture();
    if (group_snap.n == 0u)
    {
        return 0u;
    }
    for (i = 0u; i < group_snap.n; i++)
    {
        float dx = group_snap.wx[i] - group_nav_wx;
        float dy = group_snap.wy[i] - group_nav_wy;
        float d = dx * dx + dy * dy;
        if (d < near_d)
        {
            near_d = d;
            near_i = i;
        }
    }
    if ((near_i == 0xFFu) || (near_d > (120.0f * 120.0f)))
    {
        return 0u;
    }
    cnt = Group_Component(near_i, members);
    if (cnt == 0u)
    {
        return 0u;
    }
    (void)Group_Classify(members, cnt, &gcnt);

    if (group_category == GCAT_ISO)
    {
        for (j = 0u; j < cnt; j++)
        {
            uint8_t mi = members[j];
            if ((Group_IsGrabbable(group_snap.cls[mi]) != 0u)
                && (group_snap.dist[mi] < grab_d))
            {
                grab_d = group_snap.dist[mi];
                grab_i = mi;
            }
        }
        if (grab_i == 0xFFu)
        {
            return 0u;
        }
        /* 落单目标：已在对准位置，直接交给原抓取流程 */
        group_grab_cls = group_snap.cls[grab_i];
        group_grab_wx = group_snap.wx[grab_i];
        group_grab_wy = group_snap.wy[grab_i];
        group_grab_active = 1u;
        grab_phase = 0u;
        grab_step = 0u;
        track_mode = TMODE_NORMAL;
        lock_valid = 0u;
        mem_valid = 0u;
        group_state = GSTATE_SELECT;
        k230_req_csi0 = 0u;
        return 1u;
    }

    if (group_category == GCAT_L2 || group_category == GCAT_L1)
    {
        uint8_t other_i = 0xFFu;
        float dx, dy, len;
        if (cnt < 2u)
        {
            return 0u;
        }
        for (j = 0u; j < cnt; j++)
        {
            uint8_t mi = members[j];
            if ((Group_IsGrabbable(group_snap.cls[mi]) != 0u)
                && (group_snap.dist[mi] < grab_d))
            {
                grab_d = group_snap.dist[mi];
                grab_i = mi;
            }
        }
        if (grab_i == 0xFFu)
        {
            return 0u;
        }
        for (j = 0u; j < cnt; j++)
        {
            if (members[j] != grab_i)
            {
                other_i = members[j];
                break;
            }
        }
        if (other_i == 0xFFu)
        {
            return 0u;
        }
        dx = group_snap.wx[grab_i] - group_snap.wx[other_i];
        dy = group_snap.wy[grab_i] - group_snap.wy[other_i];
        len = sqrtf(dx * dx + dy * dy);
        if (len < 1.0f)
        {
            dx = group_snap.wx[grab_i] - nav_x;
            dy = group_snap.wy[grab_i] - nav_y;
            len = sqrtf(dx * dx + dy * dy);
            if (len < 1.0f) { return 0u; }
        }
        dx /= len; dy /= len;
        group_stage_x = group_snap.wx[grab_i] + dx * GRP_STAGE_DIST_MM;
        group_stage_y = group_snap.wy[grab_i] + dy * GRP_STAGE_DIST_MM;
        group_stage_yaw = atan2f(-dy, -dx) * 57.29578f;
        while (group_stage_yaw < 0.0f) { group_stage_yaw += 360.0f; }
    }
    else if (group_category == GCAT_M3)
    {
        uint8_t best_vert = 0xFFu;
        uint8_t a_i = 0xFFu;
        uint8_t b_i = 0xFFu;
        float best_h = -1.0f;
        float base_dx, base_dy, base_len;
        float norm_x, norm_y, dist_line;

        if (cnt < 3u)
        {
            return 0u;
        }
        for (j = 0u; j < 3u; j++)
        {
            uint8_t vi = members[j];
            uint8_t o1 = 0xFFu;
            uint8_t o2 = 0xFFu;
            float vx, vy, bx, by, h;
            uint8_t t;
            uint8_t all_grab = 1u;
            for (t = 0u; t < 3u; t++)
            {
                if (Group_IsGrabbable(group_snap.cls[members[t]]) == 0u)
                {
                    all_grab = 0u;
                }
            }
            if (all_grab == 0u)
            {
                return 0u;
            }
            for (t = 0u; t < 3u; t++)
            {
                if (members[t] == vi) { continue; }
                if (o1 == 0xFFu) { o1 = members[t]; }
                else { o2 = members[t]; }
            }
            vx = group_snap.wx[o2] - group_snap.wx[o1];
            vy = group_snap.wy[o2] - group_snap.wy[o1];
            bx = group_snap.wx[vi] - group_snap.wx[o1];
            by = group_snap.wy[vi] - group_snap.wy[o1];
            h = fabsf(vx * by - vy * bx) / (sqrtf(vx * vx + vy * vy) + 1e-3f);
            if (h > best_h)
            {
                best_h = h;
                best_vert = vi;
                a_i = o1;
                b_i = o2;
            }
        }
        if (best_vert == 0xFFu)
        {
            return 0u;
        }
        grab_i = best_vert;
        base_dx = group_snap.wx[a_i] - group_snap.wx[b_i];
        base_dy = group_snap.wy[a_i] - group_snap.wy[b_i];
        base_len = sqrtf(base_dx * base_dx + base_dy * base_dy);
        if (base_len < 1e-3f)
        {
            return 0u;
        }
        /* G 到基准线 P1-P2 的垂线方向（从基准线指向 G） */
        {
            float t = ((group_snap.wx[grab_i] - group_snap.wx[b_i]) * base_dx
                       + (group_snap.wy[grab_i] - group_snap.wy[b_i]) * base_dy)
                      / (base_len * base_len);
            float proj_x = group_snap.wx[b_i] + t * base_dx;
            float proj_y = group_snap.wy[b_i] + t * base_dy;
            norm_x = group_snap.wx[grab_i] - proj_x;
            norm_y = group_snap.wy[grab_i] - proj_y;
            dist_line = sqrtf(norm_x * norm_x + norm_y * norm_y);
            if (dist_line < 1e-3f)
            {
                norm_x = -base_dy / base_len;
                norm_y = base_dx / base_len;
            }
            else
            {
                norm_x /= dist_line;
                norm_y /= dist_line;
            }
        }
        group_stage_x = group_snap.wx[grab_i] + norm_x * GRP_STAGE_DIST_MM;
        group_stage_y = group_snap.wy[grab_i] + norm_y * GRP_STAGE_DIST_MM;
        group_stage_yaw = atan2f(-norm_y, -norm_x) * 57.29578f;
        while (group_stage_yaw < 0.0f) { group_stage_yaw += 360.0f; }
    }
    else if (group_category == GCAT_M2)
    {
        uint8_t nongrab_i = 0xFFu;
        uint8_t best_grab = 0xFFu;
        float best_far = -1.0f;
        float dx, dy, len;

        if (cnt < 3u)
        {
            return 0u;
        }
        for (j = 0u; j < cnt; j++)
        {
            uint8_t mi = members[j];
            if (Group_IsGrabbable(group_snap.cls[mi]) == 0u)
            {
                nongrab_i = mi;
            }
        }
        if (nongrab_i == 0xFFu)
        {
            return 0u;
        }
        for (j = 0u; j < cnt; j++)
        {
            uint8_t mi = members[j];
            float dxn, dyn, d;
            if (Group_IsGrabbable(group_snap.cls[mi]) == 0u)
            {
                continue;
            }
            dxn = group_snap.wx[mi] - group_snap.wx[nongrab_i];
            dyn = group_snap.wy[mi] - group_snap.wy[nongrab_i];
            d = sqrtf(dxn * dxn + dyn * dyn);
            if (d > best_far)
            {
                best_far = d;
                best_grab = mi;
            }
        }
        if (best_grab == 0xFFu)
        {
            return 0u;
        }
        grab_i = best_grab;
        dx = group_snap.wx[grab_i] - group_snap.wx[nongrab_i];
        dy = group_snap.wy[grab_i] - group_snap.wy[nongrab_i];
        len = sqrtf(dx * dx + dy * dy);
        if (len < 1.0f)
        {
            return 0u;
        }
        dx /= len; dy /= len;
        group_stage_x = group_snap.wx[grab_i] + dx * GRP_STAGE_DIST_MM;
        group_stage_y = group_snap.wy[grab_i] + dy * GRP_STAGE_DIST_MM;
        group_stage_yaw = atan2f(-dy, -dx) * 57.29578f;
        while (group_stage_yaw < 0.0f) { group_stage_yaw += 360.0f; }
    }
    else if (group_category == GCAT_M1)
    {
        uint8_t non1 = 0xFFu;
        uint8_t non2 = 0xFFu;
        float base_dx, base_dy, base_len;
        float norm_x, norm_y, dist_line;

        if (cnt < 3u)
        {
            return 0u;
        }
        for (j = 0u; j < cnt; j++)
        {
            uint8_t mi = members[j];
            if (Group_IsGrabbable(group_snap.cls[mi]) != 0u)
            {
                grab_i = mi;
            }
            else if (non1 == 0xFFu)
            {
                non1 = mi;
            }
            else if (non2 == 0xFFu)
            {
                non2 = mi;
            }
        }
        if ((grab_i == 0xFFu) || (non1 == 0xFFu) || (non2 == 0xFFu))
        {
            return 0u;
        }
        base_dx = group_snap.wx[non2] - group_snap.wx[non1];
        base_dy = group_snap.wy[non2] - group_snap.wy[non1];
        base_len = sqrtf(base_dx * base_dx + base_dy * base_dy);
        if (base_len < 1e-3f)
        {
            return 0u;
        }
        {
            float t = ((group_snap.wx[grab_i] - group_snap.wx[non1]) * base_dx
                       + (group_snap.wy[grab_i] - group_snap.wy[non1]) * base_dy)
                      / (base_len * base_len);
            float proj_x = group_snap.wx[non1] + t * base_dx;
            float proj_y = group_snap.wy[non1] + t * base_dy;
            norm_x = group_snap.wx[grab_i] - proj_x;
            norm_y = group_snap.wy[grab_i] - proj_y;
            dist_line = sqrtf(norm_x * norm_x + norm_y * norm_y);
            if (dist_line < 1e-3f)
            {
                /* 目标在连线上：选当前车所在那一侧 */
                float side = (nav_x - proj_x) * (-base_dy) + (nav_y - proj_y) * base_dx;
                norm_x = (side >= 0.0f) ? (-base_dy / base_len) : (base_dy / base_len);
                norm_y = (side >= 0.0f) ? (base_dx / base_len) : (-base_dx / base_len);
            }
            else
            {
                norm_x /= dist_line;
                norm_y /= dist_line;
            }
        }
        group_stage_x = group_snap.wx[grab_i] + norm_x * GRP_STAGE_DIST_MM;
        group_stage_y = group_snap.wy[grab_i] + norm_y * GRP_STAGE_DIST_MM;
        group_stage_yaw = atan2f(-norm_y, -norm_x) * 57.29578f;
        while (group_stage_yaw < 0.0f) { group_stage_yaw += 360.0f; }
    }
    else
    {
        return 0u;
    }

    if (grab_i == 0xFFu)
    {
        return 0u;
    }
    group_grab_cls = group_snap.cls[grab_i];
    group_grab_wx = group_snap.wx[grab_i];
    group_grab_wy = group_snap.wy[grab_i];

    /* 规划绕行中间点：如果从当前位置直着去 stage 会穿过抓取目标附近，则偏到侧面绕过去 */
    {
        float cx = nav_x;
        float cy = nav_y;
        float sx = group_stage_x;
        float sy = group_stage_y;
        float vx = sx - cx;
        float vy = sy - cy;
        float len2 = vx * vx + vy * vy;
        float t = 0.0f;
        float px, py;
        if (len2 > 1.0f)
        {
            t = ((group_grab_wx - cx) * vx + (group_grab_wy - cy) * vy) / len2;
            if (t < 0.0f) { t = 0.0f; }
            if (t > 1.0f) { t = 1.0f; }
        }
        px = cx + vx * t;
        py = cy + vy * t;
        {
            float ddx = group_grab_wx - px;
            float ddy = group_grab_wy - py;
            group_use_wp = 0u;
            if ((len2 > (30.0f * 30.0f)) && ((ddx * ddx + ddy * ddy) < (70.0f * 70.0f)))
            {
                float len = sqrtf(len2);
                float nx = -vy / len;
                float ny = vx / len;
                float mx = (cx + sx) * 0.5f;
                float my = (cy + sy) * 0.5f;
                float s1 = (mx + nx * 90.0f - group_grab_wx) * nx
                         + (my + ny * 90.0f - group_grab_wy) * ny;
                float s2 = (mx - nx * 90.0f - group_grab_wx) * (-nx)
                         + (my - ny * 90.0f - group_grab_wy) * (-ny);
                if (s1 >= s2)
                {
                    group_wp_x = mx + nx * 90.0f;
                    group_wp_y = my + ny * 90.0f;
                }
                else
                {
                    group_wp_x = mx - nx * 90.0f;
                    group_wp_y = my - ny * 90.0f;
                }
                group_use_wp = 1u;
            }
        }
    }
    group_state = (group_use_wp != 0u) ? GSTATE_POSE_WP : GSTATE_POSE_STAGE;
    Track_Stop();
    last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
    return 1u;
}

/* 返回 1 表示本周期由聚团逻辑接管；0 表示交给原抓取/导航流程 */
static uint8_t Group_Task(uint32_t now)
{
    if (group_grab_active != 0u)
    {
        return 0u;
    }
    switch (group_state)
    {
    case GSTATE_SELECT:
        Group_Select();
        return 1u;

    case GSTATE_ALIGN:
        k230_req_csi1 = 1u;
        k230_req_csi0 = 0u;
        if (Group_RotateToPoint(group_nav_wx, group_nav_wy) != 0u)
        {
            group_state = GSTATE_APPROACH200;
        }
        return 1u;

    case GSTATE_APPROACH200:
    {
        float dx = group_nav_wx - nav_x;
        float dy = group_nav_wy - nav_y;
        float d = sqrtf(dx * dx + dy * dy);
        if (d <= 205.0f)
        {
            Track_Stop();
            last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
            group_t0 = now;
            group_state = GSTATE_STOP200;
        }
        else
        {
            Group_DriveToward(group_nav_wx, group_nav_wy, GRP_APPROACH_DUTY, now);
        }
        return 1u;
    }

    case GSTATE_STOP200:
    {
        uint8_t mi;
        Track_Stop();
        last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
        if ((now - group_t0) < 2000u)
        {
            return 1u;
        }
        if (Group_Reevaluate(group_nav_wx, group_nav_wy, &mi) == 0u)
        {
            group_state = GSTATE_SELECT;
            return 1u;
        }
        if (Group_NavSelectable(group_category) == 0u)
        {
            /* 类别变成不可选取：重新选待抓取组 */
            group_state = GSTATE_SELECT;
            return 1u;
        }
        group_state = GSTATE_APPROACH100;
        return 1u;
    }

    case GSTATE_APPROACH100:
    {
        float dx = group_nav_wx - nav_x;
        float dy = group_nav_wy - nav_y;
        float d = sqrtf(dx * dx + dy * dy);
        if (d <= 105.0f)
        {
            Track_Stop();
            last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
            group_t0 = now;
            group_state = GSTATE_STOP100;
            /* 停车 5s 期间请求切回 CSI0 近距摄像头 */
            k230_req_csi1 = 0u;
            k230_req_csi0 = 1u;
        }
        else
        {
            Group_DriveToward(group_nav_wx, group_nav_wy, GRP_APPROACH_DUTY, now);
        }
        return 1u;
    }

    case GSTATE_STOP100:
    {
        Track_Stop();
        last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
        if ((now - group_t0) < 5000u)
        {
            return 1u;
        }
        if (k230_cam != 0u)
        {
            return 1u;
        }
        k230_req_csi0 = 0u;
        if (Group_PlanGrab() == 0u)
        {
            /* CSI0 近距离没凑齐组成员：回 CSI1 重新选组 */
            k230_req_csi1 = 1u;
            k230_req_csi0 = 0u;
            group_state = GSTATE_SELECT;
            return 1u;
        }
        return 0u;      /* ISO 已直接交接给原抓取流程 */
    }

    case GSTATE_POSE_WP:
        if (Group_GoToPoint(group_wp_x, group_wp_y, GRP_DIST_TOL_MM) != 0u)
        {
            group_state = GSTATE_POSE_STAGE;
        }
        return 1u;

    case GSTATE_POSE_STAGE:
        if (Group_GoToPoint(group_stage_x, group_stage_y, GRP_DIST_TOL_MM) != 0u)
        {
            group_state = GSTATE_POSE_ROT;
        }
        return 1u;

    case GSTATE_POSE_ROT:
    {
        float err = Group_Norm180(group_stage_yaw - nav_yaw_deg);
        if (fabsf(err) <= GRP_ANGLE_TOL_DEG)
        {
            Track_Stop();
            last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
            group_grab_active = 1u;
            grab_phase = 0u;
            grab_step = 0u;
            grab_tries = 0u;
            grab_act = 0u;
            push_phase = 0u;
            lock_valid = 0u;
            mem_valid = 0u;
            track_mode = TMODE_NORMAL;
            track_contact_cnt = 0u;
            align_active = 0u;
            misgrab_cnt = 0u;
            grab_offset = 0.0f;
            group_state = GSTATE_SELECT;
            k230_req_csi1 = 0u;
            k230_req_csi0 = 0u;
            return 0u;      /* 交给原抓取流程执行最终装爪/合爪 */
        }
        else
        {
            float wc = 0.0060f * err;
            if (wc > 0.35f) { wc = 0.35f; }
            if (wc < -0.35f) { wc = -0.35f; }
            wc = Track_AxisFloor(wc);
            HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
            Track_DriveXY(0.0f, 0.0f, wc);
            last_vx = 0.0f; last_vy = 0.0f; last_wc = wc;
            track_state = 2u;
        }
        return 1u;
    }

    case GSTATE_CRASH_ALIGN:
        k230_req_csi1 = 1u;
        k230_req_csi0 = 0u;
        if (Group_RotateToPoint(crash_target_wx, crash_target_wy) != 0u)
        {
            float dx = crash_target_wx - nav_x;
            float dy = crash_target_wy - nav_y;
            crash_start_x = nav_x;
            crash_start_y = nav_y;
            crash_yaw = atan2f(dy, dx) * 57.29578f;
            while (crash_yaw < 0.0f) { crash_yaw += 360.0f; }
            crash_goal_dist = sqrtf(dx * dx + dy * dy) + 50.0f;
            crash_forward = 0.0f;
            crash_t0 = now;
            group_state = GSTATE_CRASH_FWD;
        }
        return 1u;

    case GSTATE_CRASH_FWD:
    {
        float err = Group_Norm180(crash_yaw - nav_yaw_deg);
        float wc = 0.0040f * err;
        if (wc > 0.06f) { wc = 0.06f; }
        if (wc < -0.06f) { wc = -0.06f; }
        if ((crash_forward >= crash_goal_dist) || ((now - crash_t0) > 6000u))
        {
            Track_Stop();
            last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
            group_t0 = now;
            group_state = GSTATE_CRASH_STOP;
        }
        else
        {
            HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
            Track_DriveXY(GRP_CRASH_DUTY, 0.0f, wc);
            last_vx = GRP_CRASH_DUTY; last_vy = 0.0f; last_wc = wc;
            crash_forward += (odo_dy > 0.0f) ? odo_dy : 0.0f;
        }
        track_state = 9u;
        return 1u;
    }

    case GSTATE_CRASH_STOP:
        Track_Stop();
        last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
        if ((now - group_t0) >= 1000u)
        {
            ClawLog_Record(CLAWLOG_REASON_CRASH_BACK, now);
            crash_back_target = (crash_forward <= 300.0f) ? crash_forward : 300.0f;
            crash_back_dist = 0.0f;
            group_t0 = now;
            group_state = GSTATE_CRASH_BACK;
        }
        track_state = 9u;
        return 1u;

    case GSTATE_CRASH_BACK:
        if ((crash_back_dist >= crash_back_target) || ((now - group_t0) > 3000u))
        {
            Track_Stop();
            last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
            k230_req_csi1 = 1u;
            k230_req_csi0 = 0u;
            group_state = GSTATE_SELECT;
        }
        else
        {
            HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
            Track_DriveXY(-GRP_REVERSE_DUTY, 0.0f, 0.0f);
            last_vx = -GRP_REVERSE_DUTY; last_vy = 0.0f; last_wc = 0.0f;
            crash_back_dist += (odo_dy < 0.0f) ? -odo_dy : 0.0f;
        }
        track_state = 9u;
        return 1u;

    default:
        group_state = GSTATE_SELECT;
        return 0u;
    }
}

static uint8_t Group_GoToPoint(float tx, float ty, float tol)
{
    float dx = tx - nav_x;
    float dy = ty - nav_y;
    float d = sqrtf(dx * dx + dy * dy);

    if (d <= tol)
    {
        Track_Stop();
        last_vx = 0.0f; last_vy = 0.0f; last_wc = 0.0f;
        return 1u;
    }
    Group_DriveToward(tx, ty, GRP_APPROACH_DUTY, 0u);
    return 0u;
}

static void Stall_Reset(uint32_t now)
{
    uint8_t i;
    for (i = 0u; i < 4u; i++)
    {
        stall_prev_enc[i] = enc_total[i];
    }
    stall_last_move_ms = now;
    stall_inited = 1u;
}

/* 返回 1：四路编码器连续 >=10s 无任何计数变化 */
static uint8_t Stall_Update(uint32_t now)
{
    uint8_t i;
    uint8_t moved = 0u;

    if (stall_inited == 0u)
    {
        Stall_Reset(now);
        return 0u;
    }
    for (i = 0u; i < 4u; i++)
    {
        int32_t d = enc_total[i] - stall_prev_enc[i];
        stall_prev_enc[i] = enc_total[i];
        if (d != 0)
        {
            moved = 1u;
        }
    }
    if (moved != 0u)
    {
        stall_last_move_ms = now;
        return 0u;
    }
    if ((uint32_t)(now - stall_last_move_ms) >= STALL_TIMEOUT_MS)
    {
        return 1u;
    }
    return 0u;
}

/* 超过10s不动：立刻终止当前抓取/导航/聚团/冲撞任务，准备前往(1000,1000) */
static void Track_AbortToRecover(uint32_t now)
{
    uint8_t i;

    Track_Stop();
    last_vx = 0.0f;
    last_vy = 0.0f;
    last_wc = 0.0f;
    Track_ClawOpen();

    track_done = 0u;
    grab_phase = 0u;
    grab_step = 0u;
    grab_tries = 0u;
    grab_act = 0u;
    push_phase = 0u;
    nav_phase = 0u;
    nav_avoid_dist = 0.0f;
    nav_zone_x = 0.0f;
    nav_zone_y = 0.0f;
    nav_zone_ready = 0u;
    lock_valid = 0u;
    mem_valid = 0u;
    track_mode = TMODE_NORMAL;
    verify_blue = 0u;
    verify_green_ok = 0u;
    track_contact_cnt = 0u;
    align_active = 0u;
    misgrab_cnt = 0u;
    claw_preopened = 0u;
    grab_offset = 0.0f;
    startup_skip = 1u;

    group_state = GSTATE_SELECT;
    group_category = GCAT_NONE;
    group_grab_active = 0u;
    group_grabbed_cls = 0xFFu;
    group_t0 = now;

    recover_active = 1u;
    k230_req_csi1 = 0u;
    k230_req_csi0 = 0u;
    for (i = 0u; i < 4u; i++)
    {
        stall_prev_enc[i] = enc_total[i];
    }
    stall_last_move_ms = now;
}

/* 脱困：前往 (1000,1000)，到达后清理状态并重新进入待抓取目标选择 */
static void Recover_Run(uint32_t now)
{
    float dx = RECOVER_X_MM - nav_x;
    float dy = RECOVER_Y_MM - nav_y;
    float d = sqrtf(dx * dx + dy * dy);

    if (d <= RECOVER_TOL_MM)
    {
        Track_Stop();
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = 0.0f;
        recover_active = 0u;
        group_state = GSTATE_SELECT;
        group_category = GCAT_NONE;
        group_grab_active = 0u;
        group_t0 = now;
        grab_phase = 0u;
        grab_step = 0u;
        grab_tries = 0u;
        grab_act = 0u;
        push_phase = 0u;
        nav_phase = 0u;
        nav_zone_ready = 0u;
        lock_valid = 0u;
        mem_valid = 0u;
        track_mode = TMODE_NORMAL;
        verify_blue = 0u;
        verify_green_ok = 0u;
        track_contact_cnt = 0u;
        align_active = 0u;
        misgrab_cnt = 0u;
        claw_preopened = 0u;
        grab_offset = 0.0f;
        startup_skip = 1u;
        k230_req_csi1 = 1u;
        k230_req_csi0 = 0u;
        Stall_Reset(now);
        track_state = 1u;
        RecoverLog_OnArrival(now);
        return;
    }
    Group_DriveToward(RECOVER_X_MM, RECOVER_Y_MM, RECOVER_DUTY, now);
    track_state = 3u;
}

static void Track_Task(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t n;
    uint8_t i;
    uint8_t best = 0xFFu;
    int16_t best_cx = 0;
    int16_t best_cy = -1;
    int32_t err;
    int32_t aerr;
    float wc;
    float target_gy = -1.0f;
    float target_gx = 0.0f;
    uint8_t contact = 0u;
    uint8_t blue_claw = 0u;
    uint8_t obs_found = 0u;
    float obs_x = 0.0f;
    float obs_y = 0.0f;
    uint8_t target_cls;
    uint8_t cluster_near = 0u;

    Track_OdoUpdate();

    if (track_inited == 0u)
    {
        track_inited = 1u;
        track_t0 = now;
        Stall_Reset(now);
    }

    /* 脱困到位后记录每个动作及当时看到的视野（动作切换或每 500ms 记一条） */
    RecoverLog_Task(now);

    /* 时刻检测编码器：超过10s不动立即终止所有任务并前往(1000,1000) */
    if (Stall_Update(now) != 0u)
    {
        Track_AbortToRecover(now);
    }
    if (recover_active != 0u)
    {
        Recover_Run(now);
        return;
    }

    if (track_done != 0u)
    {
        track_state = (grab_phase == 4u) ? 7u : 4u;
        Track_Stop();
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = 0.0f;
        return;
    }

    /* 上电动作：先静止 4s，再 20% 前进 1.5s，然后 40% 前进 1.5s，之后进入视觉跟踪
     * 注意：40% 这段里一旦看到绿色目标，立刻转入自主抓取，不等这段走完。 */
    if ((startup_skip == 0u) && ((now - track_t0) < TRACK_START_STOP_MS))
    {
        track_state = 0u;
        Track_Stop();
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = 0.0f;
        return;
    }
    if ((startup_skip == 0u) && ((now - track_t0) < (TRACK_START_STOP_MS + TRACK_START_FWD_MS)))
    {
        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        Track_DriveXY(TRACK_START_FWD_DUTY, 0.0f, 0.0f);
        last_vx = TRACK_START_FWD_DUTY;
        last_vy = 0.0f;
        last_wc = 0.0f;
        track_state = 3u;
        return;
    }
    if ((startup_skip == 0u)
        && ((now - track_t0) < (TRACK_START_STOP_MS + TRACK_START_FWD_MS + TRACK_START_FWD2_MS)))
    {
        uint8_t gseen = 0u;
        uint8_t k;

        /* 看到绿色目标就提前结束起步，直接进入自主抓取 */
        __disable_irq();
        k = k230_box_count;
        if (k > K230_MAX_BOX)
        {
            k = K230_MAX_BOX;
        }
        for (i = 0u; i < k; i++)
        {
            /* 40% 阶段：看到任意目标（绿/黑/橙/蓝，类别0~3）就提前结束起步 */
            if (k230_cls[i] <= 3u)
            {
                gseen = 1u;
                break;
            }
        }
        __enable_irq();

        if (gseen != 0u)
        {
            startup_skip = 1u;      /* 本周期直接走下面的视觉逻辑 */
        }
        else
        {
            HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
            Track_DriveXY(TRACK_START_FWD2_DUTY, 0.0f, 0.0f);
            last_vx = TRACK_START_FWD2_DUTY;
            last_vy = 0.0f;
            last_wc = 0.0f;
            track_state = 3u;
            return;
        }
    }

    /* 新聚团判定与待抓取组选择逻辑；交接给原抓取流程后返回 0 继续往下执行 */
    if (Group_Task(now) != 0u)
    {
        return;
    }

    /* 最高优先级：爪子闭合时里面有蓝色、或夹到 2 个及以上绿色 -> 立即开爪倒车
     * 撞散冲撞期间除外：那是故意闭爪去撞，撞完会自己判定后退。 */
    if ((claw_ready == 0u) && (grab_phase <= 1u)
        && (track_mode != TMODE_VERIFY) && (track_mode != TMODE_REVERSE)
        && (track_mode != TMODE_BACK200) && (track_mode != TMODE_SCATTER))
    {
        if ((Track_BlueInClaw() != 0u) || (Track_GreenInClawCount() >= 2u))
        {
            ClawLog_Record(CLAWLOG_REASON_IMMEDIATE, now);
            if (misgrab_cnt < 4u)
            {
                misgrab_cnt++;
            }
            Track_ClawOpen();
            rev_dist = 0.0f;
            blue_clear_ms = now;
            mode_t0 = now;
            track_mode = TMODE_REVERSE;
            track_state = 6u;
            return;
        }
    }

    /* 抓满两个绿块后：按场地坐标导航去红色安全区（不依赖视野） */
    if (grab_phase == 3u)
    {
        Track_NavToZone();
        return;
    }

    /* 目标聚在一起：执行“闭爪冲撞 -> 后退 -> 观察” */
    if (track_mode == TMODE_SCATTER)
    {
        Track_Scatter(now);
        return;
    }

    /* ---- 取最近一帧 K230 数据 ---- */
    __disable_irq();
    n = k230_box_count;
    if (n > K230_MAX_BOX)
    {
        n = K230_MAX_BOX;
    }

    /* 蓝色：是否已进到爪子区域；同时找正前方最近的挡路蓝方块 */
    for (i = 0u; i < n; i++)
    {
        float gx;
        float gy;

        if (k230_cls[i] != TRACK_BLUE_CLS)
        {
            continue;
        }
        gx = k230_gx[i];
        gy = k230_gy[i];

        if ((gy > 0.0f)
            && (Claw_InPoly(claw_poly_closed, gx, gy, -CLAW_CLOSED_EXPAND_MM) != 0u))
        {
            blue_claw = 1u;
        }
        if ((gy > TRACK_OBS_MIN_MM) && (gy <= TRACK_OBS_MAX_MM)
            && (gx >= -TRACK_OBS_CORR_MM) && (gx <= TRACK_OBS_CORR_MM))
        {
            if ((obs_found == 0u) || (gy < obs_y))
            {
                obs_found = 1u;
                obs_x = gx;
                obs_y = gy;
            }
        }
    }

    /* 目标选择：
     *   阶段0（抓第一个绿块）：选类别 0 中底边最低（最近）的一个；
     *   阶段1（抓第二个绿块）：先按像素邻域锁定上一帧目标，锁定丢失后再
     *       “选次近”（排除已经夹在爪子里、离车很近的那个）。
     *   阶段3（去红色安全区）在函数开头已交给 Track_NavToZone 处理。
     */
    target_cls = 0u;

    if (group_grab_active != 0u)
    {
        /* 聚团逻辑已经绕行到抓取位姿：锁定指定世界坐标的目标 */
        uint8_t fbest = 0xFFu;
        float fbest_d2 = 1.0e9f;
        float rad = nav_yaw_deg * 0.0174533f;
        float cr = cosf(rad);
        float sr = sinf(rad);

        target_cls = group_grab_cls;
        for (i = 0u; i < n; i++)
        {
            float gx;
            float gy;
            float wx;
            float wy;
            float dx;
            float dy;
            float d2;

            if (k230_cls[i] != target_cls)
            {
                continue;
            }
            gx = k230_gx[i];
            gy = k230_gy[i];
            wx = nav_x + gy * cr + gx * sr;
            wy = nav_y + gy * sr - gx * cr;
            if (Safe_TargetInSafeZone(wx, wy) != 0u)
            {
                continue;
            }
            dx = wx - group_grab_wx;
            dy = wy - group_grab_wy;
            d2 = dx * dx + dy * dy;
            if (d2 < fbest_d2)
            {
                fbest_d2 = d2;
                fbest = i;
            }
        }
        if (fbest != 0xFFu)
        {
            best = fbest;
            best_cx = k230_cx[fbest];
            best_cy = k230_cy[fbest];
            lock_cx = best_cx;
            lock_cy = best_cy;
            lock_valid = 1u;
            lock_ms = now;
        }
        else
        {
            best = 0xFFu;
        }
    }
    else if (grab_phase == 0u)
    {
        /* 新规则：不再判断“落单”，直接选最近的绿色目标（像素底边最低） */
        for (i = 0u; i < n; i++)
        {
            if (k230_cls[i] != target_cls)
            {
                continue;
            }
            if (k230_cy[i] > best_cy)
            {
                best_cy = k230_cy[i];
                best_cx = k230_cx[i];
                best = i;
            }
        }
#if 0
        /* 旧规则（保留备份）：优先选“落单”的绿方块（附近没有别的绿/蓝目标） */
        {
            uint8_t iso = 0xFFu;
            int16_t iso_cy = -1;

            for (i = 0u; i < n; i++)
            {
                if (k230_cls[i] != target_cls)
                {
                    continue;
                }
                if ((Track_IsIsolated(i, n) != 0u) && (k230_cy[i] > iso_cy))
                {
                    iso_cy = k230_cy[i];
                    iso = i;
                }
            }
            if (iso != 0xFFu)
            {
                best = iso;
                best_cx = k230_cx[iso];
                best_cy = k230_cy[iso];
            }
        }
#endif
    }
    else
    {
        /* 锁定跟踪：取与上一帧位置最接近的目标 */
        if (lock_valid != 0u)
        {
            int32_t best_d2 = 0x7FFFFFF;
            for (i = 0u; i < n; i++)
            {
                int32_t dx;
                int32_t dy;
                int32_t d2;

                if (k230_cls[i] != target_cls)
                {
                    continue;
                }
                dx = (int32_t)k230_cx[i] - (int32_t)lock_cx;
                dy = (int32_t)k230_cy[i] - (int32_t)lock_cy;
                if (dx < 0) { dx = -dx; }
                if (dy < 0) { dy = -dy; }
                if ((dx <= TRACK_LOCK_RADIUS_PX) && (dy <= TRACK_LOCK_RADIUS_PX))
                {
                    d2 = dx * dx + dy * dy;
                    if (d2 < best_d2)
                    {
                        best_d2 = d2;
                        best = i;
                    }
                }
            }
        }
        /* 锁定丢失：重新选次近，排除爪子里那个；优先选落单的目标 */
        if ((best == 0xFFu) && ((now - lock_ms) >= TRACK_LOCK_LOST_MS))
        {
            int16_t sel_cy = -1;
            uint8_t iso = 0xFFu;
            int16_t iso_cy = -1;

            for (i = 0u; i < n; i++)
            {
                int16_t dxc;

                if (k230_cls[i] != target_cls)
                {
                    continue;
                }
                if (Claw_InPoly(claw_poly_closed, k230_gx[i], k230_gy[i], -CLAW_CLOSED_EXPAND_MM) != 0u)
                {
                    continue;
                }
                dxc = (int16_t)(k230_cx[i] - TRACK_CENTER_PX);
                if (dxc < 0) { dxc = (int16_t)(-dxc); }
                if ((dxc <= 60) && (k230_cy[i] >= 330))
                {
                    continue;
                }
                if (k230_cy[i] > sel_cy)
                {
                    sel_cy = k230_cy[i];
                    best = i;
                }
                if ((Track_IsIsolated(i, n) != 0u) && (k230_cy[i] > iso_cy))
                {
                    iso_cy = k230_cy[i];
                    iso = i;
                }
            }
            if (iso != 0xFFu)
            {
                best = iso;
            }
        }
        if (best != 0xFFu)
        {
            best_cx = k230_cx[best];
            best_cy = k230_cy[best];
            lock_cx = best_cx;
            lock_cy = best_cy;
            lock_valid = 1u;
            lock_ms = now;
        }
        else
        {
            best_cy = -1;
        }
    }

    if (best != 0xFFu)
    {
        target_gy = k230_gy[best];
        target_gx = k230_gx[best];
        if ((group_grab_active != 0u) || (target_cls == 0u))
        {
            /* 按周围蓝色位置规划对准位置，避免把蓝色夹进来 */
            grab_offset = Track_PlanOffset(target_gx, target_gy, n);
        }

        /* 目标是否和别的绿/蓝方块聚在一起（只对抓第一块时判断） */
#if 0
        /* 旧规则（保留备份）：聚团判断，用于撞散 */
        if ((grab_phase == 0u) && (k230_cls[best] == 0u))
        {
            for (i = 0u; i < n; i++)
            {
                float ddx;
                float ddy;

                if (i == best)
                {
                    continue;
                }
                if ((k230_cls[i] != 0u) && (k230_cls[i] != TRACK_BLUE_CLS))
                {
                    continue;
                }
                if ((k230_gy[i] <= 10.0f) || (k230_gy[i] > SCATTER_NEAR_MM))
                {
                    continue;
                }
                ddx = k230_gx[i] - target_gx;
                ddy = k230_gy[i] - target_gy;
                if ((ddx * ddx + ddy * ddy) <= (SCATTER_CLUSTER_MM * SCATTER_CLUSTER_MM))
                {
                    cluster_near++;
                }
            }
        }
#endif
    }
    {
        uint32_t cnt = k230_frame_cnt;
        if (cnt != track_last_cnt)
        {
            track_last_cnt = cnt;
            track_frame_ms = now;
        }
    }
    __enable_irq();

    /* K230 链路中断（800ms 没有新帧）：停车，但保留目标记忆好继续 */
    if ((now - track_frame_ms) >= TRACK_LOST_MS)
    {
        track_contact_cnt = 0u;
        track_state = 1u;
        track_mode = TMODE_NORMAL;
        Track_Stop();
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = 0.0f;
        return;
    }

    /* 更新目标记忆：只要看到过就记住，之后不再过期 */
    if (best != 0xFFu)
    {
        mem_x = target_gx;
        mem_y = target_gy;
        mem_valid = 1u;
        mem_ms = now;
    }

    /* ---- 闭爪后的爪内检测：必须恰好只有 1 个绿色目标 ---- */
    if (track_mode == TMODE_VERIFY)
    {
        uint8_t green_claw = Track_GreenInClawCount();

        Track_Stop();
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = 0.0f;

        if ((blue_claw != 0u) || (green_claw >= 2u))
        {
            verify_blue = 1u;       /* 爪内含蓝色或不止一个绿色：不合格 */
        }
        if ((blue_claw == 0u) && (green_claw == 1u))
        {
            verify_green_ok = 1u;   /* 出现过“恰好一个绿色目标” */
        }
        if ((now - mode_t0) >= TRACK_VERIFY_MS)
        {
            if ((verify_blue == 0u) && (verify_green_ok != 0u))
            {
                /* 有且只有一个绿色目标：照常返回安全区 */
                misgrab_cnt = 0u;
                group_grabbed_cls = target_cls;
                grab_phase = 3u;
                lock_valid = 0u;
                lock_ms = now - TRACK_LOCK_LOST_MS;
                mem_valid = 0u;
                grab_offset = 0.0f;
                grab_ok = 1u;
                nav_phase = 0u;
                nav_avoid_dist = 0.0f;
                nav_zone_ready = 0u;
                track_mode = TMODE_NORMAL;
                track_state = 7u;
            }
            else
            {
                /* 爪内不是恰好一个绿色（含没有目标）：开爪一次，倒车 200mm 后重选 */
                ClawLog_Record(CLAWLOG_REASON_VERIFY_FAIL, now);
                Track_ClawOpen();
                rev_dist = 0.0f;
                mode_t0 = now;
                track_mode = TMODE_BACK200;
                track_state = 6u;
            }
        }
        return;
    }

    /* ---- 爪内检测不合格：已开爪，倒车 200mm 后重新选取待抓取目标 ---- */
    if (track_mode == TMODE_BACK200)
    {
        if ((rev_dist >= TRACK_BACK200_MM) || ((now - mode_t0) >= TRACK_BACK200_MS))
        {
            Track_Stop();
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            /* 清理抓取状态并交回聚团判定重新选目标 */
            grab_phase = 0u;
            grab_step = 0u;
            grab_tries = 0u;
            grab_act = 0u;
            push_phase = 0u;
            lock_valid = 0u;
            mem_valid = 0u;
            claw_preopened = 0u;
            track_contact_cnt = 0u;
            align_active = 0u;
            misgrab_cnt = 0u;
            grab_offset = 0.0f;
            group_grabbed_cls = 0xFFu;
            group_grab_active = 0u;
            group_category = GCAT_NONE;
            group_state = GSTATE_SELECT;
            group_t0 = now;
            track_mode = TMODE_NORMAL;
            k230_req_csi1 = 1u;
            k230_req_csi0 = 0u;
            track_state = 1u;
            return;
        }
        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        Track_DriveXY(-TRACK_REVERSE_DUTY, 0.0f, 0.0f);
        last_vx = -TRACK_REVERSE_DUTY;
        last_vy = 0.0f;
        last_wc = 0.0f;
        rev_dist += (odo_dy < 0.0f) ? -odo_dy : 0.0f;
        track_state = 6u;
        return;
    }

    /* ---- 误抓后倒车脱离 ---- */
    if (track_mode == TMODE_REVERSE)
    {
        if ((Track_BlueInClaw() != 0u) || (Track_GreenInClawCount() >= 2u))
        {
            blue_clear_ms = now;
        }
        if (((now - blue_clear_ms) >= TRACK_CLEAR_MS)
            || (rev_dist >= TRACK_REVERSE_MAX_MM)
            || ((now - mode_t0) >= TRACK_REVERSE_MAX_MS))
        {
            Track_Stop();
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            /* 回到第一阶段重新找绿色目标（爪口保持张开，记忆保留） */
            grab_phase = 0u;
            lock_valid = 0u;
            claw_preopened = 0u;
            grab_step = 0u;
            track_contact_cnt = 0u;
            track_mode = TMODE_NORMAL;
            track_state = 1u;
            return;
        }
        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        Track_DriveXY(-TRACK_REVERSE_DUTY, 0.0f, 0.0f);
        last_vx = -TRACK_REVERSE_DUTY;
        last_vy = 0.0f;
        last_wc = 0.0f;
        rev_dist += (odo_dy < 0.0f) ? -odo_dy : 0.0f;
        track_state = 6u;
        return;
    }

    /* ---- 绕行：横向平移让开蓝色障碍（视野丢失也继续走完） ---- */
    if (track_mode == TMODE_AVOID)
    {
        if (((obs_found == 0u) && (avoid_dist >= 40.0f)) || (avoid_dist >= TRACK_AVOID_MM))
        {
            track_mode = TMODE_NORMAL;
        }
        else
        {
            float vy = (avoid_side == 0u) ? TRACK_AVOID_DUTY : -TRACK_AVOID_DUTY;

            HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
            Track_DriveXY(0.0f, vy, 0.0f);
            last_vx = 0.0f;
            last_vy = vy;
            last_wc = 0.0f;
            avoid_dist += (odo_dx < 0.0f) ? -odo_dx : odo_dx;
            track_state = 5u;
            return;
        }
    }

    /* ---- 视野丢失：用记忆位置继续靠近，不要一丢就停 ----
     * 装爪阶段（grab_step != 0）不在这里处理，直接交给下面的装爪逻辑用记忆继续。 */
    if ((best == 0xFFu) && (grab_step == 0u))
    {
        float bearing;
        float ab;
        float mdist = sqrtf(mem_x * mem_x + mem_y * mem_y);

        track_contact_cnt = 0u;

        /* 没有记忆、或已经回到记忆点附近但还看不到目标：原地旋转搜索，绝不停车 */
        if ((mem_valid == 0u) || (mdist < 90.0f))
        {
            HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
            wc = TRACK_SEARCH_DUTY;
            Track_DriveXY(0.0f, 0.0f, wc);
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = wc;
            track_state = 10u;
            if (track_mode == TMODE_NORMAL)
            {
                Track_FirstOpen();
            }
            return;
        }

        bearing = atan2f(mem_x, (mem_y > 40.0f) ? mem_y : 40.0f) * 57.29578f;
        ab = (bearing < 0.0f) ? -bearing : bearing;

        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        if (ab > TRACK_ALIGN_DEG)
        {
            track_state = 2u;
            wc = -TRACK_KP_TURN_DEG * bearing;
            if (wc > TRACK_DUTY) { wc = TRACK_DUTY; }
            if (wc < -TRACK_DUTY) { wc = -TRACK_DUTY; }
            wc = Track_AxisFloor(wc);       /* 按记忆转向也至少 22% */
            Track_DriveXY(0.0f, 0.0f, wc);
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = wc;
        }
        else
        {
            float wcm;

            track_state = 5u;
            wc = -TRACK_KP_STEER_DEG * bearing;
            if (wc > TRACK_STEER_MAX) { wc = TRACK_STEER_MAX; }
            if (wc < -TRACK_STEER_MAX) { wc = -TRACK_STEER_MAX; }
            /* 前进基准按差动抬升：保证慢的那侧也不低于 22%，避免单侧卡住 */
            wcm = (wc < 0.0f) ? -wc : wc;
            Track_DriveXY(TRACK_MIN_DUTY + wcm, 0.0f, wc);
            last_vx = TRACK_MIN_DUTY + wcm;
            last_vy = 0.0f;
            last_wc = wc;
        }
        if (track_mode == TMODE_NORMAL)
        {
            Track_FirstOpen();
        }
        return;
    }

    err = (int32_t)best_cx - TRACK_CENTER_PX;
    aerr = (err < 0) ? -err : err;

#if 0
    /* 旧逻辑（保留备份）：目标聚在一起先闭爪冲撞撞散，再后退观察重新选目标 */
    if ((grab_phase == 0u) && (cluster_near != 0u)
        && ((now - scatter_cool_ms) >= SCATTER_COOLDOWN_MS))
    {
        scatter_step = 0u;
        scatter_t0 = now;
        scatter_dist = 0.0f;
        track_mode = TMODE_SCATTER;
        Track_Stop();
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = 0.0f;
        track_state = 9u;
        return;
    }
#endif

    /* 蓝色挡在车与绿色目标之间：横向让开（装爪阶段交给新流程处理） */
    if ((obs_found != 0u) && (obs_y < (target_gy - 25.0f)) && (grab_step == 0u))
    {
        track_mode = TMODE_AVOID;
        avoid_side = (obs_x > 0.0f) ? 0u : 1u;   /* 障碍偏右 -> 向左让 */
        avoid_dist = 0.0f;
        track_state = 5u;
        Track_Stop();
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = 0.0f;
        return;
    }

#if 0
    /* ===== 旧抓取逻辑（保留备份）：接触判定 + 闭爪 + 误抓确认 ===== */
    /* 接触（闭爪）判定：绿色必须在闭爪标定区内（离边界留 3mm 余量）、
     * 且横向对准规划位置，爪内不能有蓝色，距离不超过停车深度。
     * 连续 3 个周期成立才闭爪。
     */
    contact = 0u;
    if ((grab_ok != 0u) && (blue_claw == 0u) && (claw_ready != 0u)
        && (target_gy > 0.0f) && (target_gy <= Claw_StopDepth())
        && (Claw_InPoly(claw_poly_closed, target_gx, target_gy, CLAW_MARGIN_MM) != 0u)
        && (fabsf(target_gx - grab_offset) <= TRACK_ALIGN_TOL_MM))
    {
        contact = 1u;
    }

    if (contact != 0u)
    {
        track_contact_cnt++;
        if (track_contact_cnt >= TRACK_CONFIRM_N)
        {
            track_contact_cnt = 0u;
            Track_Stop();

            Track_ClawClose();

            /* 闭爪后先确认是不是抓到了蓝色 */
            verify_blue = 0u;
            mode_t0 = now;
            track_mode = TMODE_VERIFY;
            track_state = 4u;
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            return;
        }
    }
    else
    {
        track_contact_cnt = 0u;
    }

    /* 抓取前必须保证爪子是张开的：接近目标时如果还没开爪就先开 */
    if ((grab_phase != 3u) && (claw_ready == 0u)
        && (target_gy > 0.0f) && (target_gy <= TRACK_PREOPEN_MM))
    {
        claw_preopened = 1u;
        Track_ClawOpen();
    }
#endif
    (void)contact;

    /* ================= 新抓取流程 =================
     * 0 接近：跟到目标 100mm 内
     * 1 停车 0.5s，停车期间执行 1 次开爪
     * 2 装爪：以开爪范围为基准 —— 最上边是爪子开口，左右其他边是不可通过的
     *   实体边，最下边是车体。用实体边拨开其他目标，让目标从开口进入并越过
     *   上边 >= 20mm；期间若有别的目标进了开爪范围，先移动让它离开。
     * 3 闭爪完成，直接去红色安全区。
     */
    if (grab_step == 0u)
    {
        if ((target_gy > 0.0f) && (target_gy <= GRAB_ENTRY_MM))
        {
            Track_Stop();
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            Track_ClawOpen();              /* 停车期间执行一次开爪 */
            grab_t0 = now;
            grab_tries = 0u;
            grab_act = 0u;
            grab_step = 1u;
            track_state = 4u;
            return;
        }
    }
    else if (grab_step == 1u)
    {
        Track_Stop();
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = 0.0f;
        if ((now - grab_t0) >= GRAB_OPEN_HOLD_MS)
        {
            grab_step = 2u;
            grab_t0 = now;
        }
        track_state = 4u;
        return;
    }
    else if (grab_step == 2u)
    {
        float tx = target_gx;
        float ty = target_gy;
        float mouth_lo = CLAW_MOUTH_XL + TRACK_CUBE_HALF_MM;
        float mouth_hi = CLAW_MOUTH_XR - TRACK_CUBE_HALF_MM;
        uint8_t other_in = 0u;
        float other_x = 0.0f;
        uint8_t side_near = 0u;
        float side_x = 0.0f;

        /* 看不到目标就用里程推算的记忆位置继续，绝不因此停车 */
        if ((best == 0xFFu) && (mem_valid != 0u))
        {
            tx = mem_x;
            ty = mem_y;
        }
        if (ty < 5.0f)
        {
            ty = 5.0f;
        }

        /* 正在执行一次“实体边横拨”或“短促后抖”：先把这段走完 */
        if (grab_act != 0u)
        {
            if ((now - grab_act_t0) < GRAB_ACT_MS)
            {
                if (grab_act == 2u)
                {
                    Track_DriveXY(-GRAB_INSERT_DUTY, 0.0f, 0.0f);
                    last_vx = -GRAB_INSERT_DUTY;
                    last_vy = 0.0f;
                }
                else
                {
                    float vy = (grab_act_dir > 0) ? GRAB_SWEEP_DUTY : -GRAB_SWEEP_DUTY;

                    Track_DriveXY(0.0f, vy, 0.0f);
                    last_vx = 0.0f;
                    last_vy = vy;
                }
                last_wc = 0.0f;
                HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
                track_state = 4u;
                return;
            }
            grab_act = 0u;
            grab_tries++;
        }

        /* 找爪内的其他目标，和贴在实体边外侧的目标 */
        for (i = 0u; i < n; i++)
        {
            if (i == best)
            {
                continue;
            }
            if ((k230_cls[i] != 0u) && (k230_cls[i] != TRACK_BLUE_CLS))
            {
                continue;
            }
            if ((k230_gy[i] > 10.0f) && (k230_gy[i] <= CLAW_MOUTH_Y)
                && (Claw_InPoly(claw_poly_open, k230_gx[i], k230_gy[i], 0.0f) != 0u))
            {
                if (other_in == 0u)
                {
                    other_in = 1u;
                    other_x = k230_gx[i];
                }
            }
            else if ((k230_gy[i] > 20.0f) && (k230_gy[i] < ty)
                && (Claw_InPoly(claw_poly_open, k230_gx[i], k230_gy[i], -30.0f) != 0u))
            {
                if (side_near == 0u)
                {
                    side_near = 1u;
                    side_x = k230_gx[i];
                }
            }
        }

        /* 目标已经越过开口 20mm：合爪前确认爪内只有它 */
        if (ty <= (CLAW_MOUTH_Y - GRAB_CROSS_MM))
        {
            if (other_in == 0u)
            {
                /* 开爪范围内只有要抓的目标：立刻停车闭爪，进入爪内检测 */
                Track_Stop();
                Track_ClawClose();
                last_vx = 0.0f;
                last_vy = 0.0f;
                last_wc = 0.0f;
                grab_step = 3u;
                verify_blue = 0u;
                verify_green_ok = 0u;
                mode_t0 = now;
                track_mode = TMODE_VERIFY;
                track_state = 4u;
                return;
            }

            /* 爪内还有别的目标：用实体边左右拨，拨不掉再短促后抖，
             * 把多余目标从开口抖出去（只抖一小段，随即继续装爪） */
            grab_act = (((grab_tries % 3u) == 2u) ? 2u : 1u);
            grab_act_dir = (other_x > 0.0f) ? -1 : 1;
            grab_act_t0 = now;
            Track_Stop();
            last_vx = 0.0f;
            last_vy = 0.0f;
            last_wc = 0.0f;
            track_state = 4u;
            return;
        }

        /* ---------- 爪尖前推：把围在目标旁边的其他物体顶走 ---------- */
        if (push_phase == 0u)
        {
            uint8_t cand = 0u;
            float cand_x = 0.0f;
            float cand_y = 0.0f;
            float cand_d2 = 1.0e9f;

            for (i = 0u; i < n; i++)
            {
                float ddx;
                float ddy;
                float d2;

                if (i == best)
                {
                    continue;
                }
                if ((k230_cls[i] != 0u) && (k230_cls[i] != TRACK_BLUE_CLS))
                {
                    continue;
                }
                if ((k230_gy[i] < 40.0f) || (k230_gy[i] > (ty + 40.0f)))
                {
                    continue;
                }
                if ((k230_gx[i] < -140.0f) || (k230_gx[i] > 140.0f))
                {
                    continue;
                }
                ddx = k230_gx[i] - tx;
                ddy = k230_gy[i] - ty;
                d2 = ddx * ddx + ddy * ddy;
                if ((d2 <= (80.0f * 80.0f)) && (d2 < cand_d2))
                {
                    cand_d2 = d2;
                    cand_x = k230_gx[i];
                    cand_y = k230_gy[i];
                    cand = 1u;
                }
            }

            if ((cand != 0u) && ((now - push_cool_ms) >= CLAW_TIP_COOLDOWN_MS))
            {
                /* 物体在左半边用左爪尖，右半边用右爪尖 */
                push_side = (cand_x <= 0.0f) ? 1 : -1;
                push_x = cand_x;
                push_y = cand_y;
                push_y0 = cand_y;
                push_phase = 1u;
                push_t0 = now;
            }
        }

        if (push_phase != 0u)
        {
            uint8_t found = 0u;
            float best_d2 = 1.0e9f;
            float nx = push_x;
            float ny = push_y;

            /* 跟踪被推的物体：取离上次位置最近的那个 */
            for (i = 0u; i < n; i++)
            {
                float ddx;
                float ddy;
                float d2;

                if (i == best)
                {
                    continue;
                }
                if ((k230_cls[i] != 0u) && (k230_cls[i] != TRACK_BLUE_CLS))
                {
                    continue;
                }
                ddx = k230_gx[i] - push_x;
                ddy = k230_gy[i] - push_y;
                d2 = ddx * ddx + ddy * ddy;
                if ((d2 <= (80.0f * 80.0f)) && (d2 < best_d2))
                {
                    best_d2 = d2;
                    nx = k230_gx[i];
                    ny = k230_gy[i];
                    found = 1u;
                }
            }
            if (found != 0u)
            {
                push_x = nx;
                push_y = ny;
            }

            if ((now - push_t0) >= CLAW_TIP_MAX_MS)
            {
                push_phase = 0u;
                push_cool_ms = now;
            }
            else if (push_phase == 1u)
            {
                /* 对位：让爪尖正好落在“物体坐标 ±10mm”上 */
                float tipx = (push_side > 0) ? (CLAW_MOUTH_XL - CLAW_TIP_DX_MM)
                                             : (CLAW_MOUTH_XR + CLAW_TIP_DX_MM);
                float err = push_x - tipx;

                if ((err > CLAW_TIP_ALIGN_MM) || (err < -CLAW_TIP_ALIGN_MM))
                {
                    float vy = (err > 0.0f) ? -GRAB_SWEEP_DUTY : GRAB_SWEEP_DUTY;

                    HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
                    Track_DriveXY(0.0f, vy, 0.0f);
                    last_vx = 0.0f;
                    last_vy = vy;
                    last_wc = 0.0f;
                    track_state = 4u;
                    return;
                }
                push_phase = 2u;
                push_y0 = push_y;
                push_t0 = now;
                return;
            }
            else
            {
                /* 前推：把物体往前顶出 40mm，或者它已经离开视野 */
                if ((found == 0u) || ((push_y - push_y0) >= CLAW_TIP_PUSH_MM))
                {
                    push_phase = 0u;
                    push_cool_ms = now;
                }
                else
                {
                    HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
                    Track_DriveXY(GRAB_INSERT_DUTY, 0.0f, 0.0f);
                    last_vx = GRAB_INSERT_DUTY;
                    last_vy = 0.0f;
                    last_wc = 0.0f;
                    track_state = 4u;
                    return;
                }
            }
        }

        if ((tx < mouth_lo) || (tx > mouth_hi))
        {
            /* 目标没有正对开口：横移把开口对过去 */
            float vy = (tx > mouth_hi) ? -GRAB_INSERT_DUTY : GRAB_INSERT_DUTY;

            HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
            Track_DriveXY(0.0f, vy, 0.0f);
            last_vx = 0.0f;
            last_vy = vy;
            last_wc = 0.0f;
            track_state = 4u;
            return;
        }

        if (side_near != 0u)
        {
            /* 目标还没进爪，但有别的目标贴在实体边外侧：横移用实体边把它推开，
             * 给要抓的目标腾出空间（被围在中间时尤其有用） */
            float vy = (side_x > 0.0f) ? -GRAB_SWEEP_DUTY : GRAB_SWEEP_DUTY;

            HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
            Track_DriveXY(0.0f, vy, 0.0f);
            last_vx = 0.0f;
            last_vy = vy;
            last_wc = 0.0f;
            track_state = 4u;
            return;
        }

        /* 还没越过开口 20mm：慢速前进把目标吃进爪里；
         * 这期间允许其他目标临时进入开爪范围 */
        HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
        Track_DriveXY(GRAB_INSERT_DUTY, 0.0f, 0.0f);
        last_vx = GRAB_INSERT_DUTY;
        last_vy = 0.0f;
        last_wc = 0.0f;
        track_state = 4u;
        return;
    }

    HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);

    /* 近距离（抓绿方块时）：改用地面坐标精对准，把绿色送到规划位置，
     * 同时保证蓝色不进爪。去红色安全区（阶段3）时不做这个偏置对准。 */
    if ((grab_phase != 3u) && (target_gy <= TRACK_FINAL_MM))
    {
        float ex = target_gx - grab_offset;
        float aex = (ex < 0.0f) ? -ex : ex;
        float vx = 0.0f;
        float vy = 0.0f;

        /* 横向对准：滞环 + 最小占空比，避免小占空比命令把轮子憋住不动 */
        if (align_active == 0u)
        {
            if (aex > (TRACK_ALIGN_TOL_MM + 6.0f))
            {
                align_active = 1u;
            }
        }
        else if (aex <= (TRACK_ALIGN_TOL_MM - 4.0f))
        {
            align_active = 0u;
        }

        if (align_active != 0u)
        {
            vy = (ex > 0.0f) ? -TRACK_MIN_DUTY : TRACK_MIN_DUTY;   /* 绿在右 -> 向右平移 */
        }
        else if (target_gy > Claw_StopDepth())
        {
            vx = TRACK_MIN_DUTY;    /* 不再用 15%，低于 20% 会卡住 */
        }

        Track_DriveXY(vx, vy, 0.0f);
        last_vx = vx;
        last_vy = vy;
        last_wc = 0.0f;
        track_state = (vx > 0.0f) ? 3u : 2u;
        Track_FirstOpen();
        return;
    }

    /* 离开精对准距离后清掉滞环状态 */
    align_active = 0u;

    if (aerr > TRACK_ALIGN_PX)
    {
        /* 偏得较多：原地转向对准，不前进 */
        track_state = 2u;
        wc = -TRACK_KP_TURN * (float)err;
        if (wc > TRACK_DUTY) { wc = TRACK_DUTY; }
        if (wc < -TRACK_DUTY) { wc = -TRACK_DUTY; }
        wc = Track_AxisFloor(wc);       /* 原地转向也至少 22%，否则转不动 */
        Track_DriveXY(0.0f, 0.0f, wc);
        last_vx = 0.0f;
        last_vy = 0.0f;
        last_wc = wc;
    }
    else
    {
        float wcm;

        /* 已对准：前进 + 小幅差动保持居中；基准按差动抬升，慢侧不低于 22% */
        track_state = 3u;
        wc = -TRACK_KP_STEER * (float)err;
        if (wc > TRACK_STEER_MAX) { wc = TRACK_STEER_MAX; }
        if (wc < -TRACK_STEER_MAX) { wc = -TRACK_STEER_MAX; }
        wcm = (wc < 0.0f) ? -wc : wc;
        Track_DriveXY(TRACK_MIN_DUTY + wcm, 0.0f, wc);
        last_vx = TRACK_MIN_DUTY + wcm;
        last_vy = 0.0f;
        last_wc = wc;
    }

    /* 小车第一次开始运动：立刻开爪一次（约 0.22s，期间电机保持当前占空比） */
    Track_FirstOpen();
}

/* ================= 陀螺仪数据记录（内部 Flash，掉电保存） =================
 * 使用 Bank1 的 Sector6 / Sector7（各 128KB，远离代码区），乒乓写入：
 *   第 1 次运行 -> Sector6，第 2 次 -> Sector7，第 3 次 -> Sector6 ...
 * 每次上电先把“上一份完整日志”复制到 RAM（prev_log_*），然后再运行并记录新日志；
 * 新日志写到另一个扇区，所以即使运行中断电，上一份完整数据也不会丢。
 *
 * Flash 布局（每个扇区）：
 *   0x00 ~ 0x1F : 日志头（magic / run_id / 采样间隔 / 上限）
 *   0x20 ~ 0x3F : 完成记录（写完才写，含样本数 + 校验和）
 *   0x40 起     : 样本记录，每条 8 字节：t_ms(2) + gx/gy/gz(各2)
 *
 * 每条记录 = 序列开始后的毫秒数 + 陀螺仪三轴原始值（32.768 LSB/dps）。
 */

#define LOG_SECTOR_A_ADDR   0x080C0000u     /* Bank1 Sector6 */
#define LOG_SECTOR_B_ADDR   0x080E0000u     /* Bank1 Sector7 */
#define LOG_MAGIC           0x4759524Fu     /* 'GYRO' */
#define LOG_DONE_MAGIC      0x444F4E45u     /* 'DONE' */
#define LOG_VERSION         1u
#define LOG_REC_OFFSET      64u
#define LOG_MAX_SAMPLES     1400u           /* 21s @ 50Hz ≈ 1050 条，留余量 */
#define LOG_SAMPLE_MS       20u

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t run_id;
    uint32_t reserved0;
    uint16_t interval_ms;
    uint16_t max_samples;
    uint32_t reserved1[3];
} LogHeader;

typedef struct
{
    uint32_t done_magic;
    uint32_t count;
    uint32_t checksum;
    uint32_t reserved[5];
} LogDone;

typedef struct
{
    uint16_t t_ms;
    int16_t  gx;
    int16_t  gy;
    int16_t  gz;
} GyroSample;

/* 上一份完整日志（上电时从 Flash 复制到 RAM，方便 ST-Link 直接读取） */
volatile uint8_t  prev_log_valid;
volatile uint32_t prev_log_run_id;
volatile uint16_t prev_log_count;
volatile uint16_t prev_log_interval_ms;
volatile uint32_t prev_log_flash_addr;
volatile int16_t  prev_gyro_min[3];
volatile int16_t  prev_gyro_max[3];
volatile uint8_t  prev_log_raw[LOG_MAX_SAMPLES * 8u];

/* 本次运行记录状态 */
volatile uint8_t  rec_state;        /* 0=未开始 1=记录中 2=完成 3=Flash错误 */
volatile uint16_t rec_count;
volatile uint32_t rec_run_id;

static uint32_t rec_flash_base;
static uint32_t rec_flash_next;
static uint32_t rec_checksum;
static uint8_t  rec_stage[32] __attribute__((aligned(32)));
static uint8_t  rec_stage_len;
static uint8_t  log_word[32] __attribute__((aligned(32)));

static uint8_t Flash_EraseSector(uint32_t base)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_err = 0;
    HAL_StatusTypeDef st;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);

    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_1;
    erase.Sector = (base == LOG_SECTOR_A_ADDR) ? FLASH_SECTOR_6 : FLASH_SECTOR_7;
    erase.NbSectors = 1;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    st = HAL_FLASHEx_Erase(&erase, &sector_err);
    HAL_FLASH_Lock();

    return (st == HAL_OK) ? 0u : 1u;
}

static uint8_t Flash_ProgramWord(uint32_t addr, const uint8_t *data)
{
    HAL_StatusTypeDef st;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);
    st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, addr, (uint32_t)(uintptr_t)data);
    HAL_FLASH_Lock();

    return (st == HAL_OK) ? 0u : 1u;
}

/* 校验并读取一个扇区的日志头；有效返回 1 */
static uint8_t Log_LoadHeader(uint32_t base, uint16_t *count, uint32_t *run_id)
{
    const LogHeader *h = (const LogHeader *)base;
    const LogDone *d = (const LogDone *)(base + 32u);
    const uint8_t *rec = (const uint8_t *)(base + LOG_REC_OFFSET);
    uint32_t sum = 0;
    uint32_t i;
    uint16_t n;

    if ((h->magic != LOG_MAGIC) || (h->version != LOG_VERSION))
    {
        return 0u;
    }
    if (d->done_magic != LOG_DONE_MAGIC)
    {
        return 0u;                      /* 上次运行没写完 */
    }

    n = (uint16_t)d->count;
    if ((n == 0u) || (n > LOG_MAX_SAMPLES) || (h->max_samples < n))
    {
        return 0u;
    }

    for (i = 0; i < ((uint32_t)n * 8u); i++)
    {
        sum += rec[i];
    }
    if (sum != d->checksum)
    {
        return 0u;
    }

    *count = n;
    *run_id = h->run_id;
    return 1u;
}

/* 把上一份日志复制到 RAM，并统计三轴最小/最大值 */
static void Log_CopyToRam(uint32_t base, uint16_t count)
{
    const uint8_t *src = (const uint8_t *)(base + LOG_REC_OFFSET);
    uint32_t i;
    int16_t v;
    int16_t mn[3];
    int16_t mx[3];
    uint8_t axis;

    for (i = 0; i < ((uint32_t)count * 8u); i++)
    {
        prev_log_raw[i] = src[i];
    }

    mn[0] = mn[1] = mn[2] = 32767;
    mx[0] = mx[1] = mx[2] = -32768;

    for (i = 0; i < count; i++)
    {
        const uint8_t *p = &prev_log_raw[i * 8u];
        for (axis = 0; axis < 3u; axis++)
        {
            v = (int16_t)((uint16_t)p[2u + axis * 2u] | ((uint16_t)p[3u + axis * 2u] << 8));
            if (v < mn[axis]) { mn[axis] = v; }
            if (v > mx[axis]) { mx[axis] = v; }
        }
    }

    for (axis = 0; axis < 3u; axis++)
    {
        prev_gyro_min[axis] = mn[axis];
        prev_gyro_max[axis] = mx[axis];
    }
}

/**
 * @brief  上电调用一次：读取上一份日志到 RAM，选择另一个扇区并擦除，准备记录
 * @note   擦除 128KB 扇区约 1~2 秒，会发生在动作序列开始之前
 */
void GyroLog_Boot(void)
{
    uint16_t count_a = 0;
    uint16_t count_b = 0;
    uint32_t id_a = 0;
    uint32_t id_b = 0;
    uint8_t ok_a = Log_LoadHeader(LOG_SECTOR_A_ADDR, &count_a, &id_a);
    uint8_t ok_b = Log_LoadHeader(LOG_SECTOR_B_ADDR, &count_b, &id_b);
    uint32_t prev_base = 0;
    uint32_t prev_id = 0;
    uint16_t prev_cnt = 0;
    uint32_t target;
    LogHeader h;
    uint8_t i;

    prev_log_valid = 0;

    if ((ok_a != 0u) && ((ok_b == 0u) || (id_a >= id_b)))
    {
        prev_base = LOG_SECTOR_A_ADDR;
        prev_id = id_a;
        prev_cnt = count_a;
    }
    else if (ok_b != 0u)
    {
        prev_base = LOG_SECTOR_B_ADDR;
        prev_id = id_b;
        prev_cnt = count_b;
    }

    if (prev_base != 0u)
    {
        prev_log_valid = 1;
        prev_log_run_id = prev_id;
        prev_log_count = prev_cnt;
        prev_log_interval_ms = LOG_SAMPLE_MS;
        prev_log_flash_addr = prev_base;
        Log_CopyToRam(prev_base, prev_cnt);
    }

    /* 新日志写到另一个扇区，保证上一份完整日志在本次运行期间不被破坏 */
    target = (prev_base == LOG_SECTOR_A_ADDR) ? LOG_SECTOR_B_ADDR : LOG_SECTOR_A_ADDR;
    rec_flash_base = target;
    rec_run_id = (prev_base != 0u) ? (prev_id + 1u) : 1u;
    rec_count = 0;
    rec_checksum = 0;
    rec_stage_len = 0;
    rec_flash_next = target + LOG_REC_OFFSET;

    if (Flash_EraseSector(target) != 0u)
    {
        rec_state = 3;                  /* Flash 错误，动作照常执行，只是不记录 */
        return;
    }

    /* 写日志头（32 字节） */
    for (i = 0; i < 32u; i++)
    {
        log_word[i] = 0;
    }
    h.magic = LOG_MAGIC;
    h.version = LOG_VERSION;
    h.run_id = rec_run_id;
    h.reserved0 = 0;
    h.interval_ms = LOG_SAMPLE_MS;
    h.max_samples = LOG_MAX_SAMPLES;
    h.reserved1[0] = 0;
    h.reserved1[1] = 0;
    h.reserved1[2] = 0;

    {
        const uint8_t *p = (const uint8_t *)&h;
        for (i = 0; i < 32u; i++)
        {
            log_word[i] = p[i];
        }
    }

    if (Flash_ProgramWord(target, log_word) != 0u)
    {
        rec_state = 3;
        return;
    }

    rec_state = 1;
}

/* 追加一条陀螺仪记录（每 20ms 调一次） */
void GyroLog_Append(uint16_t t_ms)
{
    GyroSample s;
    const uint8_t *p = (const uint8_t *)&s;
    uint8_t i;

    if ((rec_state != 1u) || (rec_count >= LOG_MAX_SAMPLES))
    {
        return;
    }

    s.t_ms = t_ms;
    s.gx = bmi_gyro_raw[0];
    s.gy = bmi_gyro_raw[1];
    s.gz = bmi_gyro_raw[2];

    for (i = 0; i < 8u; i++)
    {
        rec_stage[rec_stage_len++] = p[i];
        rec_checksum += p[i];
    }
    rec_count++;

    if (rec_stage_len >= 32u)
    {
        (void)Flash_ProgramWord(rec_flash_next, rec_stage);
        rec_flash_next += 32u;
        rec_stage_len = 0;
    }
}

/* 序列结束后调用：补写最后一个 Flash 字，再写完成标记 */
void GyroLog_Finish(void)
{
    LogDone d;
    const uint8_t *p;
    uint8_t i;

    if (rec_state != 1u)
    {
        return;
    }

    if (rec_stage_len > 0u)
    {
        while (rec_stage_len < 32u)
        {
            rec_stage[rec_stage_len++] = 0xFF;
        }
        (void)Flash_ProgramWord(rec_flash_next, rec_stage);
        rec_flash_next += 32u;
        rec_stage_len = 0;
    }

    for (i = 0; i < 32u; i++)
    {
        log_word[i] = 0;
    }
    d.done_magic = LOG_DONE_MAGIC;
    d.count = rec_count;
    d.checksum = rec_checksum;
    d.reserved[0] = 0;
    d.reserved[1] = 0;
    d.reserved[2] = 0;
    d.reserved[3] = 0;
    d.reserved[4] = 0;

    p = (const uint8_t *)&d;
    for (i = 0; i < 32u; i++)
    {
        log_word[i] = p[i];
    }
    (void)Flash_ProgramWord(rec_flash_base + 32u, log_word);

    rec_state = 2;
}

/* ================= 前 5 次前进距离记录（Flash Sector5，掉电保存） =================
 * 每次上电执行一遍：静止 3s -> 40% 占空比左平移 3s。
 * 左平移期间用 4 路编码器累计脉冲、陀螺仪记录航向：
 *   - 4 路编码器各自的增量（原始脉冲数）
 *   - 平均行驶距离 mm（默认 0.1421 mm/脉冲，可用实测数据反算修正）
 *   - 前进结束时的航向、过程中最大航向偏差
 *   - 实际前进时长
 *
 * 存储：Bank1 Sector5（0x080A0000，128KB），每次运行追加一条 32 字节记录。
 * 上电时扫描有效记录，把最近 5 条复制到 RAM（dist_* 数组）。
 * 有效记录达到 5 条后，再上电进入“只读模式”：不再运行，方便读取数据。
 * 需要开始新一批 5 次测试时，擦除 Sector5 即可（可用 STM32CubeProgrammer）。
 */

#define DIST_SECTOR_ADDR    0x080A0000u     /* Bank1 Sector5 */
#define DIST_MAGIC          0x44495354u     /* 'DIST' */
#define DIST_SLOT_SIZE      32u
#define DIST_SLOTS          4096u           /* 128KB / 32 */
#define DIST_KEEP           5u

/* 默认机械参数：13 线编码器、1:34.014、四倍频、80mm 轮径 */
#define DIST_COUNTS_PER_REV 1768.7f
/* 实测标定：5 次前进的“卷尺实测 / 编码器记录”平均比例 1.425
 * 等效轮径 = 80mm × 1.425 ≈ 114.0mm（可能是 4.5 英寸麦轮或编码器每圈脉冲不同）
 * 修正后 mm/脉冲 = π × 114.0 / 1768.7 ≈ 0.2025 */
#define DIST_WHEEL_DIA_MM   114.0f
#define DIST_MM_PER_TICK    (3.14159265f * DIST_WHEEL_DIA_MM / DIST_COUNTS_PER_REV)
/* 麦轮横移时，地面实际左移距离 ≈ 轮子滚动距离 × 0.784（5 次实测标定） */
#define STRAFE_DIST_SCALE   0.784f

typedef struct __attribute__((packed))
{
    uint32_t magic;
    uint32_t seq;           /* 运行序号，从 1 开始 */
    int16_t  enc[4];        /* 4 路编码器增量 */
    float    dist_mm;       /* 平均前进距离 */
    float    yaw_end;       /* 前进结束航向变化，deg，逆时针为正 */
    float    yaw_max;       /* 前进过程最大 |航向偏差| */
    uint16_t duration_ms;   /* 实际前进时长 */
    uint16_t checksum;      /* 前 30 字节累加和 */
} DistRecord;

/* 最近 5 次（下标 0 = 最新一次），ST-Link 可直接读取 */
volatile uint8_t  dist_count;                   /* 已加载的有效条数 0~5 */
volatile uint8_t  dist_total_valid;             /* Flash 中有效记录总数 */
volatile uint8_t  dist_run_allowed;             /* 1=本次上电运行新测试；0=只读模式 */
volatile uint32_t dist_seq[DIST_KEEP];
volatile int16_t  dist_enc[DIST_KEEP][4];
volatile float    dist_mm[DIST_KEEP];
volatile float    dist_yaw_end[DIST_KEEP];
volatile float    dist_yaw_max[DIST_KEEP];
volatile uint16_t dist_duration[DIST_KEEP];
volatile uint32_t dist_addr[DIST_KEEP];         /* 对应 Flash 地址 */
volatile uint32_t dist_next_seq;                /* 下一次运行序号 */

static uint32_t dist_write_addr;
static uint8_t  dist_word[32] __attribute__((aligned(32)));
static uint8_t  dist_meas_active;
static uint32_t dist_meas_t0;
static int32_t  dist_enc0[4];
static float    dist_yaw0;
static float    dist_yaw_max_run;
static float    dist_scale_run;

static uint16_t Dist_Checksum(const uint8_t *p)
{
    uint16_t s = 0;
    uint8_t i;

    for (i = 0; i < 30u; i++)
    {
        s = (uint16_t)(s + p[i]);
    }
    return s;
}

static uint8_t Dist_Check(const DistRecord *r)
{
    if (r->magic != DIST_MAGIC)
    {
        return 0u;
    }
    return (Dist_Checksum((const uint8_t *)r) == r->checksum) ? 1u : 0u;
}

/* 把一条记录插到 RAM 数组最前面（最新），旧的依次后移 */
static void Dist_PushRam(const DistRecord *r, uint32_t addr)
{
    uint8_t i;
    uint8_t a;

    for (i = (uint8_t)(DIST_KEEP - 1u); i > 0u; i--)
    {
        dist_seq[i] = dist_seq[i - 1u];
        for (a = 0; a < 4u; a++)
        {
            dist_enc[i][a] = dist_enc[i - 1u][a];
        }
        dist_mm[i] = dist_mm[i - 1u];
        dist_yaw_end[i] = dist_yaw_end[i - 1u];
        dist_yaw_max[i] = dist_yaw_max[i - 1u];
        dist_duration[i] = dist_duration[i - 1u];
        dist_addr[i] = dist_addr[i - 1u];
    }

    dist_seq[0] = r->seq;
    for (a = 0; a < 4u; a++)
    {
        dist_enc[0][a] = r->enc[a];
    }
    dist_mm[0] = r->dist_mm;
    dist_yaw_end[0] = r->yaw_end;
    dist_yaw_max[0] = r->yaw_max;
    dist_duration[0] = r->duration_ms;
    dist_addr[0] = addr;

    if (dist_count < DIST_KEEP)
    {
        dist_count++;
    }
}

static uint8_t Flash_EraseSector5(void)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_err = 0;
    HAL_StatusTypeDef st;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);

    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_1;
    erase.Sector = FLASH_SECTOR_5;
    erase.NbSectors = 1;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    st = HAL_FLASHEx_Erase(&erase, &sector_err);
    HAL_FLASH_Lock();

    return (st == HAL_OK) ? 0u : 1u;
}

static uint8_t Dist_Write(const DistRecord *r)
{
    const uint8_t *p = (const uint8_t *)r;
    uint8_t i;

    if ((dist_write_addr < DIST_SECTOR_ADDR) ||
        (dist_write_addr >= (DIST_SECTOR_ADDR + 0x20000u)))
    {
        return 1u;
    }

    for (i = 0; i < 32u; i++)
    {
        dist_word[i] = p[i];
    }

    if (Flash_ProgramWord(dist_write_addr, dist_word) != 0u)
    {
        return 1u;
    }

    dist_write_addr += DIST_SLOT_SIZE;
    return 0u;
}

/**
 * @brief  上电调用：扫描 Sector5，加载最近 5 条，决定本次是否运行
 */
void DistLog_Boot(void)
{
    uint32_t base = DIST_SECTOR_ADDR;
    uint32_t free_addr = 0;
    uint32_t max_seq = 0;
    uint16_t i;
    uint8_t a;

    dist_count = 0u;
    dist_total_valid = 0u;

    for (i = 0; i < DIST_KEEP; i++)
    {
        dist_seq[i] = 0u;
        for (a = 0; a < 4u; a++)
        {
            dist_enc[i][a] = 0;
        }
        dist_mm[i] = 0.0f;
        dist_yaw_end[i] = 0.0f;
        dist_yaw_max[i] = 0.0f;
        dist_duration[i] = 0u;
        dist_addr[i] = 0u;
    }

    for (i = 0; i < DIST_SLOTS; i++)
    {
        const DistRecord *r = (const DistRecord *)(base + (uint32_t)i * DIST_SLOT_SIZE);

        if (r->magic == 0xFFFFFFFFu)
        {
            if (free_addr == 0u)
            {
                free_addr = base + (uint32_t)i * DIST_SLOT_SIZE;
            }
        }
        else if (Dist_Check(r) != 0u)
        {
            if (r->seq > max_seq)
            {
                max_seq = r->seq;
            }
            Dist_PushRam(r, base + (uint32_t)i * DIST_SLOT_SIZE);
            dist_total_valid++;
        }
        else
        {
            /* 损坏/写了一半的槽位：跳过，不回绕覆盖 */
        }
    }

    if (free_addr == 0u)
    {
        /* 扇区写满：擦除后从头部继续；RAM 中已保留最近 5 条 */
        (void)Flash_EraseSector5();
        free_addr = base;
    }

    dist_write_addr = free_addr;
    dist_next_seq = max_seq + 1u;

    /* 已有 5 条有效记录 -> 只读模式，不再自动运行 */
    dist_run_allowed = (dist_total_valid < DIST_KEEP) ? 1u : 0u;
}

/* 进入前进动作时调用 */
static void Dist_MeasureStart(void)
{
    uint8_t i;

    Encoder_Poll();     /* 先同步一次计数器 */

    for (i = 0; i < 4u; i++)
    {
        dist_enc0[i] = enc_total[i];
    }
    dist_yaw0 = gyro_yaw_deg;
    dist_yaw_max_run = 0.0f;
    dist_meas_t0 = HAL_GetTick();
    /* 左/右平移用横移标定系数；前进/后退用 1.0 */
    dist_scale_run = (g_motion[1].vy != 0.0f) ? STRAFE_DIST_SCALE : 1.0f;
    dist_meas_active = 1u;
}

/* 前进过程中每 5ms 调用 */
static void Dist_MeasureUpdate(void)
{
    float d;

    if (dist_meas_active == 0u)
    {
        return;
    }

    d = gyro_yaw_deg - dist_yaw0;
    if (d < 0.0f)
    {
        d = -d;
    }
    if (d > dist_yaw_max_run)
    {
        dist_yaw_max_run = d;
    }
}

/* 前进结束时调用：结算、写 Flash、更新 RAM 最近 5 条 */
static void Dist_MeasureFinish(void)
{
    DistRecord r;
    uint8_t *p = (uint8_t *)&r;
    uint8_t i;
    int32_t delta;
    int32_t total_counts = 0;
    float sum = 0.0f;
    float dist;

    if (dist_meas_active == 0u)
    {
        return;
    }
    dist_meas_active = 0u;

    Encoder_Poll();     /* 再同步一次，拿到最终计数 */

    for (i = 0; i < 32u; i++)
    {
        p[i] = 0;
    }

    r.magic = DIST_MAGIC;
    r.seq = dist_next_seq;

    for (i = 0; i < 4u; i++)
    {
        delta = enc_total[i] - dist_enc0[i];
        if (delta > 32767)
        {
            delta = 32767;
        }
        if (delta < -32768)
        {
            delta = -32768;
        }
        r.enc[i] = (int16_t)delta;

        dist = (delta >= 0) ? (float)delta : (float)(-delta);
        total_counts += (delta >= 0) ? delta : -delta;
        sum += dist * DIST_MM_PER_TICK;
    }

    /* 四轮几乎没有脉冲（车没动/被架起）时不写记录，避免浪费一次名额 */
    if (total_counts < 100)
    {
        return;
    }

    r.dist_mm = (sum / 4.0f) * dist_scale_run;
    r.yaw_end = gyro_yaw_deg - dist_yaw0;
    r.yaw_max = dist_yaw_max_run;
    r.duration_ms = (uint16_t)(HAL_GetTick() - dist_meas_t0);
    r.checksum = Dist_Checksum(p);

    if (Dist_Write(&r) == 0u)
    {
        Dist_PushRam(&r, dist_write_addr - DIST_SLOT_SIZE);
        dist_next_seq++;
        dist_total_valid++;
    }
}

/* ---------------- BMI088 / SPI2 ---------------- */

static void MX_SPI2_Init(void)
{
    /* HSI 模式下 PLL 关闭，SPI123 默认内核时钟（PLL1Q）为 0：
     * 切到 per_ck（HSI 64MHz），BMI088 才能正常通信。 */
    MODIFY_REG(RCC->D2CCIP1R, RCC_D2CCIP1R_SPI123SEL, RCC_D2CCIP1R_SPI123SEL_2);

    hspi2.Instance = SPI2;
    hspi2.Init.Mode = SPI_MODE_MASTER;
    hspi2.Init.Direction = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi2.Init.NSS = SPI_NSS_SOFT;
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;  /* 100MHz/128 ≈ 780kHz，排查用 */
    hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.CRCPolynomial = 7;
    hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
    hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    if (HAL_SPI_Init(&hspi2) != HAL_OK)
    {
        Error_Handler();
    }
}

#if BMI_USE_BITBANG
/* 软件 SPI（模式3）：MSB 先行；SCK 空闲高；先拉低放数据，再拉高采样 */
static uint8_t bmi_spi(uint8_t *tx, uint8_t *rx, uint16_t len)
{
    uint16_t i;
    uint8_t bit;
    uint8_t out;
    uint8_t in;

    for (i = 0; i < len; i++)
    {
        out = tx[i];
        in = 0;
        for (bit = 0; bit < 8u; bit++)
        {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, (out & 0x80u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
            out = (uint8_t)(out << 1);
            for (volatile uint32_t d = 0; d < 30u; d++)
            {
            }
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
            for (volatile uint32_t d = 0; d < 30u; d++)
            {
            }
            in = (uint8_t)((in << 1) | ((HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_SET) ? 1u : 0u));
        }
        rx[i] = in;
    }
    return 0u;
}
#else
static uint8_t bmi_spi(uint8_t *tx, uint8_t *rx, uint16_t len)
{
    return (HAL_SPI_TransmitReceive(&hspi2, tx, rx, len, 50) == HAL_OK) ? 0u : 1u;
}
#endif

/* accel=1 走加速度计（读操作要插入 1 个 dummy 字节），accel=0 走陀螺仪 */
static uint8_t bmi_read(uint8_t reg, uint8_t *buf, uint16_t len, uint8_t accel)
{
    uint8_t tx[10] = {0};
    uint8_t rx[10] = {0};
    uint16_t i;
    uint16_t n;

    if (len > 6u)
    {
        return 1u;
    }

    tx[0] = (uint8_t)(reg | 0x80);          /* 最高位=1 表示读 */

    if (accel)
    {
        n = (uint16_t)(len + 2u);
        CS_GYRO(1);
        CS_ACC(0);
        if (bmi_spi(tx, rx, n) != 0u)
        {
            CS_ACC(1);
            return 1u;
        }
        CS_ACC(1);
        for (i = 0; i < len; i++)
        {
            buf[i] = rx[i + 2u];
        }
    }
    else
    {
        n = (uint16_t)(len + 1u);
        CS_ACC(1);
        CS_GYRO(0);
        if (bmi_spi(tx, rx, n) != 0u)
        {
            CS_GYRO(1);
            return 1u;
        }
        CS_GYRO(1);
        for (i = 0; i < len; i++)
        {
            buf[i] = rx[i + 1u];
        }
    }

    return 0u;
}

static uint8_t bmi_write(uint8_t reg, uint8_t val, uint8_t accel)
{
    uint8_t tx[2];
    uint8_t rx[2];

    tx[0] = (uint8_t)(reg & 0x7F);          /* 最高位=0 表示写 */
    tx[1] = val;
    rx[0] = 0;
    rx[1] = 0;

    if (accel)
    {
        CS_GYRO(1);
        CS_ACC(0);
        (void)bmi_spi(tx, rx, 2);
        CS_ACC(1);
    }
    else
    {
        CS_ACC(1);
        CS_GYRO(0);
        (void)bmi_spi(tx, rx, 2);
        CS_GYRO(1);
    }

    return 0u;
}

/* 返回状态位：0=正常；bit0=加速度计 ID 错；bit1=陀螺仪 ID 错；bit2=SPI 通信失败 */
static uint8_t BMI088_Init(void)
{
    uint8_t id_acc = 0;
    uint8_t id_gyro = 0;
    uint8_t id = 0;
    uint8_t status = 0;

    CS_ACC(1);
    CS_GYRO(1);
    HAL_Delay(50);

    /* 加速度计上电默认在 I2C 模式，CSB1 的上升沿把它切到 SPI */
    CS_ACC(0);
    HAL_Delay(1);
    CS_ACC(1);
    HAL_Delay(2);

    /* 陀螺仪同样需要 CSB2 的上升沿才从 I2C 切到 SPI */
    CS_GYRO(0);
    HAL_Delay(1);
    CS_GYRO(1);
    HAL_Delay(2);

    (void)bmi_read(0x00, &id, 1, 1);        /* 第一次读无效 */
    (void)bmi_read(0x00, &id, 1, 0);        /* 陀螺仪第一次读也丢弃 */
    HAL_Delay(1);

    if (bmi_read(0x00, &id_acc, 1, 1) != 0u)
    {
        status |= 0x04u;
    }
    if (bmi_read(0x00, &id_gyro, 1, 0) != 0u)
    {
        status |= 0x04u;
    }

    bmi_id_acc = id_acc;
    bmi_id_gyro = id_gyro;

    if (id_acc != 0x1E)
    {
        status |= 0x01u;
    }
    if (id_gyro != 0x0F)
    {
        status |= 0x02u;
    }

    /* ID 正常才继续配置 */
    if (status == 0u)
    {
        bmi_write(0x14, 0xB6, 0);           /* 陀螺仪软复位 */
        HAL_Delay(35);
        bmi_write(0x7E, 0xB6, 1);           /* 加速度计软复位 */
        HAL_Delay(55);

        /* 复位后重新切 SPI 并做一次 dummy 读 */
        CS_ACC(0);
        HAL_Delay(1);
        CS_ACC(1);
        HAL_Delay(2);
        (void)bmi_read(0x00, &id, 1, 1);

        CS_GYRO(0);
        HAL_Delay(1);
        CS_GYRO(1);
        HAL_Delay(2);
        (void)bmi_read(0x00, &id, 1, 0);

        /* 陀螺仪：±1000dps，1kHz ODR / 116Hz 带宽，normal 模式 */
        bmi_write(0x0F, 0x01, 0);
        bmi_write(0x10, 0x02, 0);
        bmi_write(0x11, 0x00, 0);
        bmi_write(0x15, 0x80, 0);

        /* 加速度计：开加速度计，800Hz，±6g */
        bmi_write(0x7C, 0x00, 1);
        HAL_Delay(2);
        bmi_write(0x7D, 0x04, 1);
        HAL_Delay(2);
        bmi_write(0x40, 0xA8, 1);
        bmi_write(0x41, 0x01, 1);           /* ±6g（0x01），对应 5460 LSB/g */

        HAL_Delay(60);

        /* 回读配置寄存器，确认写入真的生效 */
        (void)bmi_read(0x40, &bmi_cfg[0], 1, 1);
        (void)bmi_read(0x41, &bmi_cfg[1], 1, 1);
        (void)bmi_read(0x7C, &bmi_cfg[2], 1, 1);
        (void)bmi_read(0x7D, &bmi_cfg[3], 1, 1);
        (void)bmi_read(0x0F, &bmi_cfg[4], 1, 0);
        (void)bmi_read(0x10, &bmi_cfg[5], 1, 0);
        (void)bmi_read(0x11, &bmi_cfg[6], 1, 0);
        (void)bmi_read(0x15, &bmi_cfg[7], 1, 0);

        /* 原始回读：陀螺仪数据 0x02 起 6 字节（含地址回显） */
        {
            uint8_t tx[10] = {0};
            uint8_t rx[10] = {0};
            uint8_t i;

            tx[0] = 0x82;
            CS_ACC(1);
            CS_GYRO(0);
            (void)bmi_spi(tx, rx, 7);
            CS_GYRO(1);
            for (i = 0; i < 7u; i++)
            {
                bmi_dbg[i] = rx[i];
            }

            /* 加速度计数据 0x12 起 6 字节（地址 + dummy + 数据） */
            for (i = 0; i < 10u; i++)
            {
                tx[i] = 0;
                rx[i] = 0;
            }
            tx[0] = 0x92;
            CS_GYRO(1);
            CS_ACC(0);
            (void)bmi_spi(tx, rx, 8);
            CS_ACC(1);
            for (i = 0; i < 8u; i++)
            {
                bmi_dbg[7 + i] = rx[i];
            }

            (void)bmi_read(0x0A, &bmi_dbg[15], 1, 0);   /* 陀螺仪 INT_STAT_1 */
            (void)bmi_read(0x0C, &bmi_dbg[16], 1, 0);   /* 陀螺仪 FIFO_STAT */
            (void)bmi_read(0x12, &bmi_dbg[17], 1, 1);   /* 加速度计单字节 X_LSB */
            (void)bmi_read(0x22, &bmi_dbg[18], 2, 1);   /* 加速度计温度 */
        }
    }

    return status;
}

/* 读取 6 轴原始值到全局变量 */
static void BMI088_Update(void)
{
    uint8_t tx[10] = {0};
    uint8_t rx[10] = {0};
    uint8_t i;

    bmi_upd_cnt++;

    /* 陀螺仪 0x02~0x07：地址之后直接是数据 */
    tx[0] = 0x82;
    CS_ACC(1);
    CS_GYRO(0);
    if (bmi_spi(tx, rx, 7) != 0u)
    {
        bmi_upd_err |= 0x01u;
    }
    CS_GYRO(1);
    for (i = 0; i < 7u; i++)
    {
        bmi_dbg2[i] = rx[i];
    }
    bmi_gyro_raw[0] = (int16_t)((uint16_t)rx[1] | ((uint16_t)rx[2] << 8));
    bmi_gyro_raw[1] = (int16_t)((uint16_t)rx[3] | ((uint16_t)rx[4] << 8));
    bmi_gyro_raw[2] = (int16_t)((uint16_t)rx[5] | ((uint16_t)rx[6] << 8));

    /* 加速度计 0x12~0x17：地址 + 1 个 dummy 字节 + 6 字节数据，数据从 rx[2] 开始 */
    for (i = 0; i < 10u; i++)
    {
        tx[i] = 0;
        rx[i] = 0;
    }
    tx[0] = 0x92;
    CS_GYRO(1);
    CS_ACC(0);
    if (bmi_spi(tx, rx, 8) != 0u)
    {
        bmi_upd_err |= 0x02u;
    }
    CS_ACC(1);
    for (i = 0; i < 8u; i++)
    {
        bmi_dbg2[7 + i] = rx[i];
    }
    bmi_acc_raw[0] = (int16_t)((uint16_t)rx[2] | ((uint16_t)rx[3] << 8));
    bmi_acc_raw[1] = (int16_t)((uint16_t)rx[4] | ((uint16_t)rx[5] << 8));
    bmi_acc_raw[2] = (int16_t)((uint16_t)rx[6] | ((uint16_t)rx[7] << 8));
}

/* ---------------- I2C 探测（判断芯片是否在 I2C 模式/是否还活着） ---------------- */
#define I2C_SCL_H()    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET)
#define I2C_SCL_L()    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET)
#define I2C_SDA_H()    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET)
#define I2C_SDA_L()    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET)
#define I2C_SDA_READ() HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15)

static void i2c_delay(void)
{
    for (volatile uint32_t d = 0; d < 800u; d++)   /* 约 100kHz，满足 BMI088 的 400kHz 上限 */
    {
    }
}

static void i2c_start(void)
{
    I2C_SDA_H();
    I2C_SCL_H();
    i2c_delay();
    I2C_SDA_L();        /* SCL 高时 SDA 下降沿 = START */
    i2c_delay();
    I2C_SCL_L();
    i2c_delay();
}

static void i2c_stop(void)
{
    I2C_SDA_L();
    i2c_delay();
    I2C_SCL_H();
    i2c_delay();
    I2C_SDA_H();        /* SCL 高时 SDA 上升沿 = STOP */
    i2c_delay();
}

/* 返回 1 表示从机有 ACK */
static uint8_t i2c_write_byte(uint8_t b)
{
    uint8_t i;
    uint8_t ack;

    for (i = 0; i < 8u; i++)
    {
        if (b & 0x80u)
        {
            I2C_SDA_H();
        }
        else
        {
            I2C_SDA_L();
        }
        b = (uint8_t)(b << 1);
        i2c_delay();
        I2C_SCL_H();
        i2c_delay();
        I2C_SCL_L();
        i2c_delay();
    }

    I2C_SDA_H();        /* 释放 SDA，等待从机 ACK */
    i2c_delay();
    I2C_SCL_H();
    i2c_delay();
    ack = (I2C_SDA_READ() == GPIO_PIN_RESET) ? 1u : 0u;
    I2C_SCL_L();
    i2c_delay();
    return ack;
}

static uint8_t i2c_probe_addr(uint8_t addr7)
{
    uint8_t ack;

    i2c_start();
    ack = i2c_write_byte((uint8_t)(addr7 << 1));
    i2c_stop();
    return ack;
}

/* 依次探测 0x18/0x19（加速度计）和 0x68/0x69（陀螺仪） */
static void I2C_Probe(void)
{
    GPIO_InitTypeDef g = {0};
    uint8_t bits = 0;

    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Pin = GPIO_PIN_13 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13 | GPIO_PIN_15, GPIO_PIN_SET);
    HAL_Delay(5);

    /* 先记录空闲电平：正常应有上拉，SDA/SCL 都为高 */
    i2c_idle = (uint8_t)(((HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_SET) ? 0x01u : 0u)
                       | ((HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_SET) ? 0x02u : 0u));

    if (i2c_probe_addr(0x18)) { bits |= 0x01u; }
    if (i2c_probe_addr(0x19)) { bits |= 0x02u; }
    if (i2c_probe_addr(0x68)) { bits |= 0x04u; }
    if (i2c_probe_addr(0x69)) { bits |= 0x08u; }

    i2c_probe_bits = bits;
}

/* ================= 软件 PWM 舵机输出 =================
 * 本工程里能干净用作硬件 PWM 的只有 TIM5_CH3/CH4 (PA2/PA3)，
 * 其余定时器都被电机和编码器占用。软件 PWM 可以挂在任意空闲 GPIO 上，
 * 这里同时驱动 8 个常用引脚，信号线插任意一个都能出波形：
 *   PA2 PA3 PA4 PA5 PB6 PB7 PG0 PG1
 */
#define SWP_A   (GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5)
#define SWP_B   (GPIO_PIN_6 | GPIO_PIN_7)
#define SWP_G   (GPIO_PIN_0 | GPIO_PIN_1)

static void SwServo_Init(void)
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

/* 用 DWT 周期计数器做微秒延时（400MHz 下 1us = 400 周期） */
static void SwServo_EnableDWT(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    *(volatile uint32_t *)0xE0001FB0u = 0xC5ACCE55u;   /* DWT LAR 解锁 */
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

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

/* 以固定脉宽持续输出 ms 毫秒 */
/* 以固定脉宽持续输出 ms 毫秒 */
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

/* 爪子张开：正转较长时间（开爪行程长） */
static void Claw_Open(void)
{
    Servo_Run(CLAW_OPEN_US, CLAW_OPEN_MS);
    Servo_Run(CLAW_STOP_US, 50u);       /* 补一小段停转脉宽，让舵机收住 */
}

/* 爪子闭合：反转较短时间（闭爪行程短） */
static void Claw_Close(void)
{
    Servo_Run(CLAW_CLOSE_US, CLAW_CLOSE_MS);
    Servo_Run(CLAW_STOP_US, 50u);
}

/* ================= K230 通信：USART3 = PD8(TX) / PD9(RX) ================= */
static uint8_t u3_byte;          /* 中断接收的单字节 */
static uint8_t u3_state;         /* 0=等AA 1=等55 2=等len 3=收数据 4=等校验 */
static uint8_t u3_len;           /* 帧体长度 */
static uint8_t u3_idx;
static uint8_t u3_xor;           /* 运行校验 */
static uint8_t u3_buf[96];

static void MX_USART3_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_USART3_CLK_ENABLE();

    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF7_USART3;

    g.Pin = GPIO_PIN_8;                 /* USART3_TX = PD8 */
    HAL_GPIO_Init(GPIOD, &g);

    g.Pin = GPIO_PIN_9;                 /* USART3_RX = PD9 */
    HAL_GPIO_Init(GPIOD, &g);

    huart3.Instance = USART3;
    huart3.Init.BaudRate = 115200;
    huart3.Init.WordLength = UART_WORDLENGTH_8B;
    huart3.Init.StopBits = UART_STOPBITS_1;
    huart3.Init.Parity = UART_PARITY_NONE;
    huart3.Init.Mode = UART_MODE_TX_RX;
    huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart3.Init.OverSampling = UART_OVERSAMPLING_16;
    huart3.Init.OneBitSampling = UART_ONEBIT_SAMPLING_DISABLED;
    huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart3) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    u3_state = 0;
    (void)HAL_UART_Receive_IT(&huart3, &u3_byte, 1);
}

/* ---------------- 地面标定（与 PC 端 calib.json 完全一致） ----------------
 * K / dist 用于去畸变，H 为棋盘坐标单应性，ground_offset_mm 把棋盘原点
 * 平移回“车头中轴线与车头交点”。 */
#define K230_GROUND_OFFSET_MM       33.0f
#define K230_GROUND_OFFSET_CSI1_MM 150.0f
static const float k_cal_fx = 352.794942f;
static const float k_cal_fy = 352.714698f;
static const float k_cal_cx = 314.792195f;
static const float k_cal_cy = 187.710259f;
static const float k_cal_k1 =  0.000541326f;
static const float k_cal_k2 = -0.030384622f;
static const float k_cal_p1 = -0.001701947f;
static const float k_cal_p2 = -0.000444141f;
static const float k_cal_k3 =  0.003107793f;
static const float k_cal_H[9] = {
     1.097352963f, -0.003701668f, -337.318499f,
    -0.002979230f, -1.051658659f,  374.495844f,
     0.0000101758f, 0.004307078f,    1.0f
};

/* CSI1（远摄）标定，对应 /sdcard/calib_csi1.json */
static const float k_cal1_fx = 541.020559f;
static const float k_cal1_fy = 541.593952f;
static const float k_cal1_cx = 328.169702f;
static const float k_cal1_cy = 192.694143f;
static const float k_cal1_k1 =  0.072714546f;
static const float k_cal1_k2 = -0.250485461f;
static const float k_cal1_p1 =  0.000763655f;
static const float k_cal1_p2 = -0.000726582f;
static const float k_cal1_k3 =  0.127679278f;
static const float k_cal1_H[9] = {
     11.645377806f,   0.411175778f, -3884.289667f,
      0.503405406f, -17.337519055f,  6453.160517f,
     -0.001947652f,   0.066481816f,     1.0f
};

/* 像素 (px,py) -> 地面坐标 (mm)：按摄像头选择标定，去畸变后用 H 映射 */
static void K230_PixelToGroundCam(uint8_t cam, int px, int py, float *ox, float *oy)
{
    const float *H = k_cal_H;
    float fx = k_cal_fx;
    float fy = k_cal_fy;
    float cx = k_cal_cx;
    float cy = k_cal_cy;
    float k1 = k_cal_k1;
    float k2 = k_cal_k2;
    float p1 = k_cal_p1;
    float p2 = k_cal_p2;
    float k3 = k_cal_k3;
    float off = K230_GROUND_OFFSET_MM;
    float xd;
    float yd;
    float x;
    float y;
    uint8_t i;

    if (cam == 1u)
    {
        H = k_cal1_H;
        fx = k_cal1_fx;
        fy = k_cal1_fy;
        cx = k_cal1_cx;
        cy = k_cal1_cy;
        k1 = k_cal1_k1;
        k2 = k_cal1_k2;
        p1 = k_cal1_p1;
        p2 = k_cal1_p2;
        k3 = k_cal1_k3;
        off = K230_GROUND_OFFSET_CSI1_MM;
    }

    xd = ((float)px - cx) / fx;
    yd = ((float)py - cy) / fy;
    x = xd;
    y = yd;

    for (i = 0u; i < 8u; i++)
    {
        float r2 = x * x + y * y;
        float r4 = r2 * r2;
        float rad = 1.0f + k1 * r2 + k2 * r4 + k3 * r4 * r2;
        float dx = 2.0f * p1 * x * y + p2 * (r2 + 2.0f * x * x);
        float dy = p1 * (r2 + 2.0f * y * y) + 2.0f * p2 * x * y;

        x = (xd - dx) / rad;
        y = (yd - dy) / rad;
    }

    {
        float u = fx * x + cx;
        float v = fy * y + cy;
        float w = H[6] * u + H[7] * v + H[8];
        float gx;
        float gy;

        if ((w < 1e-6f) && (w > -1e-6f))
        {
            *ox = 0.0f;
            *oy = 0.0f;
            return;
        }
        gx = (H[0] * u + H[1] * v + H[2]) / w;
        gy = (H[3] * u + H[4] * v + H[5]) / w;
        *ox = gx;
        *oy = gy + off;
    }
}

/* 校验通过后解析：cam + n + n 个目标，每个 5 字节（cls + x/y 各 2 字节小端）
 * 新帧格式：AA 55 | len | cam | n | [cls xL xH yL yH] × n | xor
 * len = 2 + 5*n；cam=0 表示 CSI0，cam=1 表示 CSI1。 */
static void K230_Parse(const uint8_t *buf, uint8_t len)
{
    uint8_t cam;
    uint8_t n;
    uint8_t i;
    uint8_t green = 0u;
    uint8_t last_cls = 0xFFu;

    if (len < 2u)
    {
        return;
    }
    cam = buf[0];
    if (cam > 1u)
    {
        cam = 0u;
    }
    n = buf[1];
    if (n > K230_MAX_BOX)
    {
        n = K230_MAX_BOX;
    }
    if (len < (uint8_t)(2u + 5u * n))
    {
        return;
    }

    for (i = 0; i < n; i++)
    {
        const uint8_t *p = &buf[2u + 5u * i];
        int16_t px;
        int16_t py;
        float gx;
        float gy;

        k230_cls[i] = p[0];
        px = (int16_t)(p[1] | ((uint16_t)p[2] << 8));
        py = (int16_t)(p[3] | ((uint16_t)p[4] << 8));
        k230_cx[i] = px;
        k230_cy[i] = py;
        last_cls = p[0];

        if (p[0] == 0u)
        {
            green = 1u;
            k230_green_cx = (uint16_t)px;
            k230_green_cy = (uint16_t)py;
        }

        K230_PixelToGroundCam(cam, (int)px, (int)py, &gx, &gy);
        k230_gx[i] = gx;
        k230_gy[i] = gy;
        k230_gd[i] = sqrtf(gx * gx + gy * gy);
    }

    if (k230_first_ms == 0xFFFFFFFFu)
    {
        k230_first_ms = HAL_GetTick();
    }
    if (green != 0u)
    {
        k230_green_cnt++;
    }
    k230_last_cls = last_cls;
    k230_last_n = n;
    k230_cam = cam;

    k230_box_count = n;
    k230_frame_cnt++;
    k230_ack_pending = 1;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        uint8_t b = u3_byte;

        k230_uart_bytes++;

        switch (u3_state)
        {
        case 0:
            if (b == 0xAAu) { u3_state = 1; }
            break;
        case 1:
            if (b == 0x55u) { u3_state = 2; }
            else if (b != 0xAAu) { u3_state = 0; }
            break;
        case 2:
            if ((b == 0u) || (b > (uint8_t)sizeof(u3_buf)))
            {
                u3_state = 0;
            }
            else
            {
                u3_len = b;
                u3_idx = 0;
                u3_xor = b;
                u3_state = 3;
            }
            break;
        case 3:
            u3_buf[u3_idx++] = b;
            u3_xor ^= b;
            if (u3_idx >= u3_len) { u3_state = 4; }
            break;
        default:
            if (b == u3_xor) { K230_Parse(u3_buf, u3_len); }
            u3_state = 0;
            break;
        }

        (void)HAL_UART_Receive_IT(&huart3, &u3_byte, 1);
    }
}

/* ================= 视觉诊断日志（Bank1 Sector4，掉电保存） =================
 * 与左平移测距日志同一套思路：32 字节/条，最多 5 条，每次上电追加一条，
 * 上电满 10s 时写入，记录这段时间小车到底“看到了什么”：
 *   uart_bytes   : USART3 收到的总字节数（0 = 接线/波特率/电平问题）
 *   frames       : 校验通过的 K230 帧数（>0 = 协议和串口都通）
 *   green_frames : 含类别 0（绿方块）的帧数（0 = 没识别到/颜色干扰）
 *   first_ms     : 首帧到达时间（0xFFFFFFFF = 从未收到）
 *   last_cx/cy   : 最近一次绿方块底边中点像素坐标
 *   state        : 写日志时的跟踪状态（0 等5s/1 无数据/2 转向/3 前进/4 已接触）
 *   last_cls/n   : 最近一帧最后一个类别 / 目标个数
 * 擦除 Sector4（0x08080000）即可开始新一批 5 次。
 */
#define VIS_SECTOR_ADDR   0x08080000u    /* Bank1 Sector4 */
#define VIS_MAGIC         0x4E534956u    /* 'VISN' */
#define VIS_SLOTS         5u
#define VIS_SLOT_SIZE     32u
#define VIS_LOG_DELAY_MS  10000u

typedef struct __attribute__((packed))
{
    uint32_t magic;
    uint32_t seq;
    uint32_t frames;
    uint32_t uart_bytes;
    uint32_t green_frames;
    uint32_t first_ms;
    uint16_t last_cx;
    uint16_t last_cy;
    uint8_t  state;
    uint8_t  last_cls;
    uint8_t  last_n;
    uint8_t  checksum;      /* 前 31 字节异或 */
} VisRecord;

/* 最近 5 次（[0] = 最新），ST-Link 可直接读取 */
volatile uint8_t  vis_count;
volatile uint8_t  vis_total_valid;
volatile uint32_t vis_seq[VIS_SLOTS];
volatile uint32_t vis_frames[VIS_SLOTS];
volatile uint32_t vis_uart_bytes[VIS_SLOTS];
volatile uint32_t vis_green_frames[VIS_SLOTS];
volatile uint32_t vis_first_ms[VIS_SLOTS];
volatile int16_t  vis_last_cx[VIS_SLOTS];
volatile int16_t  vis_last_cy[VIS_SLOTS];
volatile uint8_t  vis_state[VIS_SLOTS];
volatile uint8_t  vis_last_cls[VIS_SLOTS];
volatile uint8_t  vis_last_n[VIS_SLOTS];

static uint32_t vis_write_addr;
static uint32_t vis_boot_ms;
static uint8_t  vis_pending;
static uint8_t  vis_word[32] __attribute__((aligned(32)));

static uint8_t Vis_Checksum(const uint8_t *p)
{
    uint8_t s = 0u;
    uint8_t i;

    for (i = 0u; i < 31u; i++)
    {
        s = (uint8_t)(s ^ p[i]);
    }
    return s;
}

static uint8_t Vis_Valid(const VisRecord *r)
{
    if (r->magic != VIS_MAGIC)
    {
        return 0u;
    }
    return (Vis_Checksum((const uint8_t *)r) == r->checksum) ? 1u : 0u;
}

static void Vis_RamPush(const VisRecord *r)
{
    uint8_t i;

    for (i = (uint8_t)(VIS_SLOTS - 1u); i > 0u; i--)
    {
        vis_seq[i] = vis_seq[i - 1u];
        vis_frames[i] = vis_frames[i - 1u];
        vis_uart_bytes[i] = vis_uart_bytes[i - 1u];
        vis_green_frames[i] = vis_green_frames[i - 1u];
        vis_first_ms[i] = vis_first_ms[i - 1u];
        vis_last_cx[i] = vis_last_cx[i - 1u];
        vis_last_cy[i] = vis_last_cy[i - 1u];
        vis_state[i] = vis_state[i - 1u];
        vis_last_cls[i] = vis_last_cls[i - 1u];
        vis_last_n[i] = vis_last_n[i - 1u];
    }
    vis_seq[0] = r->seq;
    vis_frames[0] = r->frames;
    vis_uart_bytes[0] = r->uart_bytes;
    vis_green_frames[0] = r->green_frames;
    vis_first_ms[0] = r->first_ms;
    vis_last_cx[0] = (int16_t)r->last_cx;
    vis_last_cy[0] = (int16_t)r->last_cy;
    vis_state[0] = r->state;
    vis_last_cls[0] = r->last_cls;
    vis_last_n[0] = r->last_n;

    if (vis_count < VIS_SLOTS)
    {
        vis_count++;
    }
}

void VisLog_Boot(void)
{
    uint32_t base = VIS_SECTOR_ADDR;
    uint32_t free_addr = 0u;
    uint8_t total = 0u;
    uint8_t i;

    vis_count = 0u;
    vis_total_valid = 0u;
    vis_pending = 0u;

    for (i = 0u; i < VIS_SLOTS; i++)
    {
        const VisRecord *r = (const VisRecord *)(base + (uint32_t)i * VIS_SLOT_SIZE);

        if (Vis_Valid(r) != 0u)
        {
            total++;
        }
        else if (free_addr == 0u)
        {
            free_addr = base + (uint32_t)i * VIS_SLOT_SIZE;
        }
    }

    vis_total_valid = total;
    if ((free_addr != 0u) && (total < VIS_SLOTS))
    {
        vis_write_addr = free_addr;
        vis_pending = 1u;
    }

    /* 载入 RAM 便于 ST-Link 查看（[0] = 最新） */
    for (i = VIS_SLOTS; i > 0u; i--)
    {
        const VisRecord *r = (const VisRecord *)(base + (uint32_t)(i - 1u) * VIS_SLOT_SIZE);

        if (Vis_Valid(r) != 0u)
        {
            Vis_RamPush(r);
        }
    }

    vis_boot_ms = HAL_GetTick();
}

void VisLog_Task(uint32_t now)
{
    VisRecord r;
    uint8_t i;

    if (vis_pending == 0u)
    {
        return;
    }
    if ((now - vis_boot_ms) < VIS_LOG_DELAY_MS)
    {
        return;
    }

    r.magic = VIS_MAGIC;
    r.seq = (uint32_t)vis_total_valid + 1u;
    r.frames = k230_frame_cnt;
    r.uart_bytes = k230_uart_bytes;
    r.green_frames = k230_green_cnt;
    r.first_ms = k230_first_ms;
    r.last_cx = k230_green_cx;
    r.last_cy = k230_green_cy;
    r.state = track_state;
    r.last_cls = k230_last_cls;
    r.last_n = k230_last_n;
    r.checksum = Vis_Checksum((const uint8_t *)&r);

    for (i = 0u; i < 32u; i++)
    {
        vis_word[i] = ((const uint8_t *)&r)[i];
    }

    vis_pending = 0u;
    if (Flash_ProgramWord(vis_write_addr, vis_word) != 0u)
    {
        return;
    }

    vis_write_addr += VIS_SLOT_SIZE;
    vis_total_valid++;
    Vis_RamPush(&r);
}

/* ================= 爪内目标倒车日志（Bank1 Sector3，掉电保存） =================
 * 每次触发倒车前写入一条 32 字节记录：记录触发瞬间闭爪/开爪标定多边形内
 * 绿色/黑色/橙色/蓝色目标的数量，以及触发原因和当前状态。
 * 存储：Bank1 Sector3（0x08060000，128KB），顺序追加，共 4096 条；
 * 上电扫描有效记录到 RAM 最新一条快照（claw_log_last_*）；
 * 写满后下一次上电自动擦除重来。可用 STM32CubeProgrammer 直接读取
 * 0x08060000 起的 32 字节记录（magic = 'CLWG'）。
 *
 * 记录布局（32 字节，小端）：
 *   0x00 magic ('CLWG')      0x04 seq          0x08 t_ms (HAL_GetTick)
 *   0x0C reason (1/2/3)
 *   0x0E 闭爪内数量: 绿/黑/橙/蓝
 *   0x12 开爪内数量: 绿/黑/橙/蓝
 *   0x16 track_mode, track_state, grab_phase, grab_step
 *   0x1A nav_phase, reserved0
 *   0x1C checksum (前 28 字节累加, uint16), reserved(2)
 */
#define CLAWLOG_SECTOR_ADDR  0x08060000u    /* Bank1 Sector3 */
#define CLAWLOG_MAGIC        0x474C5743u    /* 'CLWG' */
#define CLAWLOG_SLOT_SIZE    32u
#define CLAWLOG_SLOTS        4096u          /* 128KB / 32 */

typedef struct __attribute__((packed))
{
    uint32_t magic;
    uint32_t seq;
    uint32_t t_ms;
    uint16_t reason;
    uint8_t  green_closed;
    uint8_t  black_closed;
    uint8_t  orange_closed;
    uint8_t  blue_closed;
    uint8_t  green_open;
    uint8_t  black_open;
    uint8_t  orange_open;
    uint8_t  blue_open;
    uint8_t  track_mode;
    uint8_t  track_state;
    uint8_t  grab_phase;
    uint8_t  grab_step;
    uint8_t  nav_phase;
    uint8_t  reserved0;
    uint16_t checksum;
    uint8_t  reserved1[2];
} ClawLogRecord;

/* 供 ST-Link 直接查看 */
volatile uint16_t claw_log_total_valid;     /* Flash 中有效记录总数 */
volatile uint32_t claw_log_next_seq;        /* 下一条记录序号 */
volatile uint32_t claw_log_write_addr;      /* 下一次写入地址 */
volatile uint8_t  claw_log_last_valid;
volatile uint32_t claw_log_last_seq;
volatile uint16_t claw_log_last_reason;
volatile uint8_t  claw_log_last_closed[4];  /* 最新一条闭爪内：绿/黑/橙/蓝 */
volatile uint8_t  claw_log_last_open[4];    /* 最新一条开爪内：绿/黑/橙/蓝 */

static uint8_t claw_log_word[32] __attribute__((aligned(32)));

static uint16_t ClawLog_Checksum(const uint8_t *p)
{
    uint16_t s = 0u;
    uint8_t i;

    for (i = 0u; i < 28u; i++)
    {
        s = (uint16_t)(s + p[i]);
    }
    return s;
}

static uint8_t ClawLog_Valid(const ClawLogRecord *r)
{
    if (r->magic != CLAWLOG_MAGIC)
    {
        return 0u;
    }
    return (ClawLog_Checksum((const uint8_t *)r) == r->checksum) ? 1u : 0u;
}

static void ClawLog_UpdateLast(const ClawLogRecord *r)
{
    claw_log_last_valid = 1u;
    claw_log_last_seq = r->seq;
    claw_log_last_reason = r->reason;
    claw_log_last_closed[0] = r->green_closed;
    claw_log_last_closed[1] = r->black_closed;
    claw_log_last_closed[2] = r->orange_closed;
    claw_log_last_closed[3] = r->blue_closed;
    claw_log_last_open[0] = r->green_open;
    claw_log_last_open[1] = r->black_open;
    claw_log_last_open[2] = r->orange_open;
    claw_log_last_open[3] = r->blue_open;
}

static uint8_t ClawLog_EraseSector(void)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_err = 0;
    HAL_StatusTypeDef st;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);

    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_1;
    erase.Sector = FLASH_SECTOR_3;
    erase.NbSectors = 1;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    st = HAL_FLASHEx_Erase(&erase, &sector_err);
    HAL_FLASH_Lock();

    return (st == HAL_OK) ? 0u : 1u;
}

void ClawLog_Boot(void)
{
    uint32_t base = CLAWLOG_SECTOR_ADDR;
    uint32_t free_addr = 0u;
    uint16_t total = 0u;
    uint32_t max_seq = 0u;
    uint32_t last_seq_seen = 0u;
    uint8_t  have_last = 0u;
    uint16_t i;

    claw_log_total_valid = 0u;
    claw_log_next_seq = 1u;
    claw_log_write_addr = base;
    claw_log_last_valid = 0u;
    claw_log_last_seq = 0u;
    claw_log_last_reason = 0u;
    for (i = 0u; i < 4u; i++)
    {
        claw_log_last_closed[i] = 0u;
        claw_log_last_open[i] = 0u;
    }

    for (i = 0u; i < CLAWLOG_SLOTS; i++)
    {
        uint32_t addr = base + (uint32_t)i * CLAWLOG_SLOT_SIZE;
        const ClawLogRecord *r = (const ClawLogRecord *)addr;

        if (r->magic == 0xFFFFFFFFu)
        {
            if (free_addr == 0u)
            {
                free_addr = addr;
            }
        }
        else if (ClawLog_Valid(r) != 0u)
        {
            total++;
            if (r->seq > max_seq)
            {
                max_seq = r->seq;
            }
            if ((have_last == 0u) || (r->seq >= last_seq_seen))
            {
                have_last = 1u;
                last_seq_seen = r->seq;
                ClawLog_UpdateLast(r);
            }
        }
    }

    if (free_addr == 0u)
    {
        /* 扇区写满：擦除后从头开始记录 */
        if (ClawLog_EraseSector() != 0u)
        {
            claw_log_write_addr = 0xFFFFFFFFu;  /* 擦除失败：本次不记录 */
            return;
        }
        free_addr = base;
        total = 0u;
        max_seq = 0u;
        claw_log_last_valid = 0u;
    }

    claw_log_total_valid = total;
    claw_log_next_seq = max_seq + 1u;
    claw_log_write_addr = free_addr;
}

/* 触发倒车前调用：记录当前帧爪内各目标数量（写入 Flash，掉电保存） */
static void ClawLog_Record(uint8_t reason, uint32_t now)
{
    ClawLogRecord r;
    uint8_t closed[4] = {0u, 0u, 0u, 0u};
    uint8_t opened[4] = {0u, 0u, 0u, 0u};
    uint8_t i;
    uint8_t k;
    uint8_t cls;

    if ((claw_log_write_addr < CLAWLOG_SECTOR_ADDR)
        || (claw_log_write_addr >= (CLAWLOG_SECTOR_ADDR + 0x20000u)))
    {
        return;
    }

    __disable_irq();
    k = k230_box_count;
    if (k > K230_MAX_BOX)
    {
        k = K230_MAX_BOX;
    }
    for (i = 0u; i < k; i++)
    {
        float gx = k230_gx[i];
        float gy = k230_gy[i];

        cls = k230_cls[i];
        if ((cls > 3u) || (gy <= 0.0f))
        {
            continue;
        }
        if (Claw_InPoly(claw_poly_closed, gx, gy, -CLAW_CLOSED_EXPAND_MM) != 0u)
        {
            closed[cls]++;
        }
        /* 蓝色用与 Track_BlueInClaw 相同的开爪外扩余量，其余用开爪轮廓 */
        if (Claw_InPoly(claw_poly_open, gx, gy,
                        (cls == 3u) ? (-CLAW_PRIO_MARGIN_MM) : 0.0f) != 0u)
        {
            opened[cls]++;
        }
    }
    __enable_irq();

    r.magic = CLAWLOG_MAGIC;
    r.seq = claw_log_next_seq;
    r.t_ms = now;
    r.reason = (uint16_t)reason;
    r.green_closed = closed[0];
    r.black_closed = closed[1];
    r.orange_closed = closed[2];
    r.blue_closed = closed[3];
    r.green_open = opened[0];
    r.black_open = opened[1];
    r.orange_open = opened[2];
    r.blue_open = opened[3];
    r.track_mode = track_mode;
    r.track_state = track_state;
    r.grab_phase = grab_phase;
    r.grab_step = grab_step;
    r.nav_phase = nav_phase;
    r.reserved0 = 0u;
    r.checksum = ClawLog_Checksum((const uint8_t *)&r);
    r.reserved1[0] = 0u;
    r.reserved1[1] = 0u;

    for (i = 0u; i < 32u; i++)
    {
        claw_log_word[i] = ((const uint8_t *)&r)[i];
    }

    if (Flash_ProgramWord(claw_log_write_addr, claw_log_word) != 0u)
    {
        return;
    }

    ClawLog_UpdateLast(&r);
    claw_log_total_valid++;
    claw_log_next_seq++;
    claw_log_write_addr += CLAWLOG_SLOT_SIZE;
}

/* ================= 脱困到位后动作/视野日志（Bank1 Sector2，掉电保存） =================
 * 触发脱困并到达(1000,1000)后开始记录：每次动作切换或每500ms写一条64字节记录，
 * 记录执行的动作、控制状态、运动指令、场地坐标，以及 K230 当前帧看到的各类目标
 * 数量和最近目标坐标。
 * 存储：Bank1 Sector2（0x08040000，128KB），64字节/条，共2048条；
 * 上电扫描有效记录，最新一条同步到 recover_log_last_*；写满后下次上电自动擦除。
 *
 * 记录布局（64字节，小端）：
 *   0x00 magic ('RLOG')      0x04 seq          0x08 t_ms
 *   0x0C action              0x0D track_state  0x0E group_state  0x0F track_mode
 *   0x10 grab_phase          0x11 grab_step    0x12 cam          0x13 box_count
 *   0x14 near_cls            0x15 reserved0
 *   0x16 near_gx (int16)     0x18 near_gy (int16)
 *   0x1A cmd_vx*1000 (int16) 0x1C cmd_vy*1000  0x1E cmd_wc*1000
 *   0x20 nav_x_mm (int16)    0x22 nav_y_mm     0x24 nav_yaw*10
 *   0x26 cls_count[8]（类别0~7各多少个）
 *   0x2E checksum (前46字节累加, uint16)   0x30~0x3F reserved
 *
 * action 取值：
 *   0=脱困到位 1=停车等待摄像头 2=原地旋转搜索 3=原地转向对准
 *   4=前进/平移接近 5=停200mm判定 6=停100mm等CSI0 7=装爪/闭爪
 *   8=闭爪后爪内检测 9=倒车 10=返回安全区导航 11=聚团冲撞
 *   12=脱困前往(1000,1000) 13=绕行/记忆前进 14=其他停车 15=其他
 */
#define RLOG_SECTOR_ADDR     0x08040000u    /* Bank1 Sector2 */
#define RLOG_MAGIC           0x524C4F47u    /* 'RLOG' */
#define RLOG_SLOT_SIZE       64u
#define RLOG_SLOTS           2048u          /* 128KB / 64 */
#define RLOG_PERIOD_MS       500u
#define RLOG_MIN_GAP_MS      100u

#define RLOG_ACT_ARRIVED     0u
#define RLOG_ACT_WAIT_CAM    1u
#define RLOG_ACT_SEARCH_ROT  2u
#define RLOG_ACT_TURN_ALIGN  3u
#define RLOG_ACT_APPROACH    4u
#define RLOG_ACT_STOP200     5u
#define RLOG_ACT_STOP100     6u
#define RLOG_ACT_GRAB        7u
#define RLOG_ACT_VERIFY      8u
#define RLOG_ACT_REVERSE     9u
#define RLOG_ACT_NAV_ZONE    10u
#define RLOG_ACT_CRASH       11u
#define RLOG_ACT_RECOVER     12u
#define RLOG_ACT_AVOID       13u
#define RLOG_ACT_STOP        14u
#define RLOG_ACT_OTHER       15u

typedef struct __attribute__((packed))
{
    uint32_t magic;
    uint32_t seq;
    uint32_t t_ms;
    uint8_t  action;
    uint8_t  track_state;
    uint8_t  group_state;
    uint8_t  track_mode;
    uint8_t  grab_phase;
    uint8_t  grab_step;
    uint8_t  cam;
    uint8_t  box_count;
    uint8_t  near_cls;
    uint8_t  reserved0;
    int16_t  near_gx;
    int16_t  near_gy;
    int16_t  cmd_vx;
    int16_t  cmd_vy;
    int16_t  cmd_wc;
    int16_t  nav_x_mm;
    int16_t  nav_y_mm;
    int16_t  yaw_deg10;
    uint8_t  cls_count[8];
    uint16_t checksum;
    uint8_t  reserved1[16];
} RecoverLogRecord;

/* 供 ST-Link 直接查看 */
volatile uint16_t recover_log_total_valid;
volatile uint32_t recover_log_next_seq;
volatile uint32_t recover_log_write_addr;
volatile uint8_t  recover_log_last_valid;
volatile uint8_t  recover_log_last_action;
volatile uint8_t  recover_log_last_cam;
volatile uint8_t  recover_log_last_boxes;
volatile uint8_t  recover_log_last_cls_count[8];
volatile int16_t  recover_log_last_near_gx;
volatile int16_t  recover_log_last_near_gy;

static uint8_t  recover_log_active;
static uint8_t  recover_log_have_last;
static uint8_t  recover_log_logged_action;
static uint32_t recover_log_last_ms;
static uint8_t  recover_log_word[64] __attribute__((aligned(32)));

static int16_t RecoverLog_I16(float v)
{
    if (v > 32000.0f)
    {
        return 32000;
    }
    if (v < -32000.0f)
    {
        return -32000;
    }
    return (int16_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

static uint16_t RecoverLog_Checksum(const uint8_t *p)
{
    uint16_t s = 0u;
    uint8_t i;

    for (i = 0u; i < 46u; i++)
    {
        s = (uint16_t)(s + p[i]);
    }
    return s;
}

static uint8_t RecoverLog_Valid(const RecoverLogRecord *r)
{
    if (r->magic != RLOG_MAGIC)
    {
        return 0u;
    }
    return (RecoverLog_Checksum((const uint8_t *)r) == r->checksum) ? 1u : 0u;
}

static void RecoverLog_UpdateLast(const RecoverLogRecord *r)
{
    uint8_t i;

    recover_log_last_valid = 1u;
    recover_log_last_action = r->action;
    recover_log_last_cam = r->cam;
    recover_log_last_boxes = r->box_count;
    for (i = 0u; i < 8u; i++)
    {
        recover_log_last_cls_count[i] = r->cls_count[i];
    }
    recover_log_last_near_gx = r->near_gx;
    recover_log_last_near_gy = r->near_gy;
}

static uint8_t RecoverLog_EraseSector(void)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_err = 0;
    HAL_StatusTypeDef st;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);

    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_1;
    erase.Sector = FLASH_SECTOR_2;
    erase.NbSectors = 1;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    st = HAL_FLASHEx_Erase(&erase, &sector_err);
    HAL_FLASH_Lock();

    return (st == HAL_OK) ? 0u : 1u;
}

void RecoverLog_Boot(void)
{
    uint32_t base = RLOG_SECTOR_ADDR;
    uint32_t free_addr = 0u;
    uint16_t total = 0u;
    uint32_t max_seq = 0u;
    uint32_t last_seq_seen = 0u;
    uint8_t  have_last = 0u;
    uint16_t i;

    recover_log_total_valid = 0u;
    recover_log_next_seq = 1u;
    recover_log_write_addr = base;
    recover_log_last_valid = 0u;
    recover_log_last_action = 0u;
    recover_log_last_cam = 0u;
    recover_log_last_boxes = 0u;
    recover_log_last_near_gx = 0;
    recover_log_last_near_gy = 0;
    for (i = 0u; i < 8u; i++)
    {
        recover_log_last_cls_count[i] = 0u;
    }
    recover_log_active = 0u;
    recover_log_have_last = 0u;
    recover_log_last_ms = 0u;

    for (i = 0u; i < RLOG_SLOTS; i++)
    {
        uint32_t addr = base + (uint32_t)i * RLOG_SLOT_SIZE;
        const RecoverLogRecord *r = (const RecoverLogRecord *)addr;

        if (r->magic == 0xFFFFFFFFu)
        {
            if (free_addr == 0u)
            {
                free_addr = addr;
            }
        }
        else if (RecoverLog_Valid(r) != 0u)
        {
            total++;
            if (r->seq > max_seq)
            {
                max_seq = r->seq;
            }
            if ((have_last == 0u) || (r->seq >= last_seq_seen))
            {
                have_last = 1u;
                last_seq_seen = r->seq;
                RecoverLog_UpdateLast(r);
            }
        }
    }

    if (free_addr == 0u)
    {
        /* 扇区写满：擦除后从头开始记录 */
        if (RecoverLog_EraseSector() != 0u)
        {
            recover_log_write_addr = 0xFFFFFFFFu;
            return;
        }
        free_addr = base;
        total = 0u;
        max_seq = 0u;
        recover_log_last_valid = 0u;
    }

    recover_log_total_valid = total;
    recover_log_next_seq = max_seq + 1u;
    recover_log_write_addr = free_addr;
}

static uint8_t RecoverLog_ActionCode(void)
{
    if (recover_active != 0u)
    {
        return RLOG_ACT_RECOVER;
    }
    if (grab_phase == 3u)
    {
        return RLOG_ACT_NAV_ZONE;
    }

    if (group_grab_active == 0u)
    {
        switch (group_state)
        {
        case GSTATE_SELECT:
            if (k230_cam != 1u)
            {
                return RLOG_ACT_WAIT_CAM;
            }
            if ((last_vx == 0.0f) && (last_vy == 0.0f)
                && ((last_wc > 0.05f) || (last_wc < -0.05f)))
            {
                return RLOG_ACT_SEARCH_ROT;
            }
            return RLOG_ACT_STOP;
        case GSTATE_ALIGN:
            return RLOG_ACT_TURN_ALIGN;
        case GSTATE_APPROACH200:
        case GSTATE_APPROACH100:
            if ((last_vx == 0.0f) && (last_vy == 0.0f)
                && ((last_wc > 0.05f) || (last_wc < -0.05f)))
            {
                return RLOG_ACT_TURN_ALIGN;
            }
            return RLOG_ACT_APPROACH;
        case GSTATE_STOP200:
            return RLOG_ACT_STOP200;
        case GSTATE_STOP100:
            return RLOG_ACT_STOP100;
        case GSTATE_POSE_WP:
        case GSTATE_POSE_STAGE:
            if ((last_vx == 0.0f) && (last_vy == 0.0f)
                && ((last_wc > 0.05f) || (last_wc < -0.05f)))
            {
                return RLOG_ACT_TURN_ALIGN;
            }
            return RLOG_ACT_APPROACH;
        case GSTATE_POSE_ROT:
            return RLOG_ACT_TURN_ALIGN;
        case GSTATE_CRASH_ALIGN:
        case GSTATE_CRASH_FWD:
        case GSTATE_CRASH_STOP:
        case GSTATE_CRASH_BACK:
            return RLOG_ACT_CRASH;
        default:
            return RLOG_ACT_OTHER;
        }
    }

    if (track_mode == TMODE_VERIFY)
    {
        return RLOG_ACT_VERIFY;
    }
    if ((track_mode == TMODE_REVERSE) || (track_mode == TMODE_BACK200))
    {
        return RLOG_ACT_REVERSE;
    }
    if (track_mode == TMODE_AVOID)
    {
        return RLOG_ACT_AVOID;
    }
    if (track_mode == TMODE_SCATTER)
    {
        return RLOG_ACT_CRASH;
    }
    if ((grab_step == 1u) || (grab_step == 2u))
    {
        return RLOG_ACT_GRAB;
    }
    if (track_state == 10u)
    {
        return RLOG_ACT_SEARCH_ROT;
    }
    if (track_state == 2u)
    {
        return RLOG_ACT_TURN_ALIGN;
    }
    if (track_state == 3u)
    {
        return RLOG_ACT_APPROACH;
    }
    if (track_state == 5u)
    {
        return RLOG_ACT_AVOID;
    }
    if (track_state == 6u)
    {
        return RLOG_ACT_REVERSE;
    }
    if (track_state == 4u)
    {
        return RLOG_ACT_GRAB;
    }
    if (track_state == 7u)
    {
        return RLOG_ACT_NAV_ZONE;
    }
    if (track_state == 9u)
    {
        return RLOG_ACT_CRASH;
    }
    return RLOG_ACT_STOP;
}

static uint8_t RecoverLog_Write(uint8_t action, uint32_t now)
{
    RecoverLogRecord r;
    uint8_t counts[8] = {0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    uint8_t i;
    uint8_t k;
    uint8_t cls;
    uint8_t near_cls = 0xFFu;
    float near_d = 1.0e30f;
    float near_gx = 0.0f;
    float near_gy = 0.0f;

    if ((recover_log_write_addr < RLOG_SECTOR_ADDR)
        || (recover_log_write_addr >= (RLOG_SECTOR_ADDR + 0x20000u)))
    {
        return 0u;
    }

    __disable_irq();
    k = k230_box_count;
    if (k > K230_MAX_BOX)
    {
        k = K230_MAX_BOX;
    }
    for (i = 0u; i < k; i++)
    {
        cls = k230_cls[i];
        if (cls < 8u)
        {
            counts[cls]++;
        }
        if (cls <= 3u)
        {
            float gx = k230_gx[i];
            float gy = k230_gy[i];
            float d = k230_gd[i];

            if (d <= 0.0f)
            {
                d = sqrtf(gx * gx + gy * gy);
            }
            if (d < near_d)
            {
                near_d = d;
                near_cls = cls;
                near_gx = gx;
                near_gy = gy;
            }
        }
    }
    __enable_irq();

    for (i = 0u; i < 64u; i++)
    {
        recover_log_word[i] = 0u;
    }
    r.magic = RLOG_MAGIC;
    r.seq = recover_log_next_seq;
    r.t_ms = now;
    r.action = action;
    r.track_state = track_state;
    r.group_state = group_state;
    r.track_mode = track_mode;
    r.grab_phase = grab_phase;
    r.grab_step = grab_step;
    r.cam = k230_cam;
    r.box_count = k;
    r.near_cls = near_cls;
    r.reserved0 = 0u;
    r.near_gx = RecoverLog_I16(near_gx);
    r.near_gy = RecoverLog_I16(near_gy);
    r.cmd_vx = RecoverLog_I16(last_vx * 1000.0f);
    r.cmd_vy = RecoverLog_I16(last_vy * 1000.0f);
    r.cmd_wc = RecoverLog_I16(last_wc * 1000.0f);
    r.nav_x_mm = RecoverLog_I16(nav_x);
    r.nav_y_mm = RecoverLog_I16(nav_y);
    r.yaw_deg10 = RecoverLog_I16(nav_yaw_deg * 10.0f);
    for (i = 0u; i < 8u; i++)
    {
        r.cls_count[i] = counts[i];
    }
    r.checksum = RecoverLog_Checksum((const uint8_t *)&r);
    for (i = 0u; i < 16u; i++)
    {
        r.reserved1[i] = 0u;
    }

    for (i = 0u; i < 64u; i++)
    {
        recover_log_word[i] = ((const uint8_t *)&r)[i];
    }

    if (Flash_ProgramWord(recover_log_write_addr, recover_log_word) != 0u)
    {
        return 0u;
    }
    if (Flash_ProgramWord(recover_log_write_addr + 32u, &recover_log_word[32]) != 0u)
    {
        recover_log_write_addr = 0xFFFFFFFFu;   /* 第二条字写失败：停止继续写 */
        return 0u;
    }

    RecoverLog_UpdateLast(&r);
    recover_log_total_valid++;
    recover_log_next_seq++;
    recover_log_write_addr += RLOG_SLOT_SIZE;
    return 1u;
}

/* 脱困到达 (1000,1000) 时调用：开始记录并写一条“到位”记录 */
static void RecoverLog_OnArrival(uint32_t now)
{
    recover_log_active = 1u;
    recover_log_have_last = 0u;
    if (RecoverLog_Write(RLOG_ACT_ARRIVED, now) != 0u)
    {
        recover_log_logged_action = RLOG_ACT_ARRIVED;
        recover_log_last_ms = now;
        recover_log_have_last = 1u;
    }
    else
    {
        recover_log_active = 0u;
    }
}

/* 每 5ms 调用：动作切换或每 500ms 记录一条动作 + 视野快照 */
static void RecoverLog_Task(uint32_t now)
{
    uint8_t action;

    if (recover_log_active == 0u)
    {
        return;
    }
    action = RecoverLog_ActionCode();
    if (recover_log_have_last != 0u)
    {
        if (action == recover_log_logged_action)
        {
            if ((uint32_t)(now - recover_log_last_ms) < RLOG_PERIOD_MS)
            {
                return;
            }
        }
        else
        {
            if ((uint32_t)(now - recover_log_last_ms) < RLOG_MIN_GAP_MS)
            {
                return;
            }
        }
    }
    if (RecoverLog_Write(action, now) != 0u)
    {
        recover_log_logged_action = action;
        recover_log_last_ms = now;
        recover_log_have_last = 1u;
    }
    else
    {
        recover_log_active = 0u;
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_TIM1_Init();
    MX_TIM5_Init();
    MX_TIM15_Init();
    MX_ENC_Init();
    MX_USART3_Init();

    /* 四轮全部停止：TB6612 失能 + 四路占空比清零 */
    HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_RESET);
    Motor_Set(0, 0.0f);
    Motor_Set(1, 0.0f);
    Motor_Set(2, 0.0f);
    Motor_Set(3, 0.0f);

    /* 上电先给停转脉宽，避免上电瞬间乱动 */
    Servo_SetPulse(SERVO_STOP_US);

    /* 启动 SPI 并初始化 BMI088 */
#if !BMI_USE_BITBANG
    MX_SPI2_Init();
#endif
    bmi_status = BMI088_Init();

    /* 用 I2C 再探一次：有 ACK 说明芯片活着、只是当前在 I2C 模式 */
    I2C_Probe();

    /* I2C 探测把 PB13/PB15 改成了 GPIO，这里必须恢复成 SPI2 复用，
     * 否则主循环里后续所有 SPI 传输都会失败（HAL_SPI_TransmitReceive 返回错误） */
    {
        GPIO_InitTypeDef g = {0};

        g.Mode = GPIO_MODE_AF_PP;
        g.Pull = GPIO_PULLUP;
        g.Speed = GPIO_SPEED_FREQ_HIGH;
        g.Alternate = GPIO_AF5_SPI2;
        g.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
        HAL_GPIO_Init(GPIOB, &g);
    }

    /* 只输出 1500us 停止脉宽：舵机保持不转
     * 信号线插 PA2/PA3/PA4/PA5/PB6/PB7/PG0/PG1 任意一个都输出同样波形 */
    SwServo_EnableDWT();
    SwServo_Init();

    /* 加载最近 5 次前进记录；不足 5 次则本次继续运行并记录 */
    DistLog_Boot();
    VisLog_Boot();
    ClawLog_Boot();
    RecoverLog_Boot();

    {
        uint32_t seen = 0;
        uint32_t ctrl_tick = 0;
        uint32_t log_tick = 0;
        uint32_t retry_tick = 0;
        uint32_t ro_tick = 0;
        uint32_t cam_cmd_tick = 0;

        while (1)
        {
            uint32_t now = HAL_GetTick();
            main_heartbeat++;

            /* ---- 5ms 控制周期：陀螺仪 -> 航向 -> 运动 ---- */
            if ((now - ctrl_tick) >= CTRL_PERIOD_MS)
            {
                uint32_t dt_ms = now - ctrl_tick;
                ctrl_tick = now;

                if (dt_ms > 50u)
                {
                    dt_ms = 50u;        /* 阻塞后避免积分跳变 */
                }

                if (bmi_status == 0u)
                {
                    BMI088_Update();
                    Gyro_Update((float)dt_ms / 1000.0f);
                }

                Encoder_Poll();     /* 硬件编码器计数累加 */

                /* 视觉引导：静止 5s 后自主接近绿方块，接触立即停车 */
                Track_Task();
                VisLog_Task(now);

                /* 旧版 50Hz 陀螺仪日志本次不启用（rec_state 始终为 0） */
                if ((bmi_status == 0u) && (motion_running != 0u) && ((now - log_tick) >= 20u))
                {
                    log_tick = now;
                    GyroLog_Append((uint16_t)motion_total_ms);
                }
                if ((motion_done != 0u) && (rec_state == 1u))
                {
                    GyroLog_Finish();
                }
            }

            /* ID 没读通就每 500ms 重新初始化一次 */
            if ((bmi_status != 0u) && ((now - retry_tick) >= 500u))
            {
                retry_tick = now;
                gyro_ready = 0u;
                gyro_cal_sum = 0.0f;
                gyro_cal_n = 0u;
                bmi_status = BMI088_Init();
            }

            /* 收到一帧有效坐标就回一个 'K' */
            if (k230_ack_pending)
            {
                k230_ack_pending = 0;
                (void)HAL_UART_Transmit(&huart3, (uint8_t *)"K", 1u, 10u);
            }

            /* 返回阶段请求 K230 切到 CSI1：每 100ms 发一次 'S'，直到取到区域坐标 */
            if (k230_req_csi1 != 0u)
            {
                if ((now - cam_cmd_tick) >= 100u)
                {
                    uint8_t cmd = (uint8_t)'S';
                    cam_cmd_tick = now;
                    (void)HAL_UART_Transmit(&huart3, &cmd, 1u, 10u);
                }
            }
            else if (k230_req_csi0 != 0u)
            {
                if ((now - cam_cmd_tick) >= 100u)
                {
                    uint8_t cmd = (uint8_t)'R';
                    cam_cmd_tick = now;
                    (void)HAL_UART_Transmit(&huart3, &cmd, 1u, 10u);
                }
            }

            /* 每收到 10 帧翻转一次蓝灯 */
            if (k230_frame_cnt != seen)
            {
                seen = k230_frame_cnt;
                if ((seen % 10u) == 0u)
                {
                    HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
                }
            }

            HAL_Delay(1);
        }
    }
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY))
    {
    }

    /* 本板 2026-12-08 实测 HSE/PLL 无法锁定（多档 VCO 都失败），改用 HSI 64MHz */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_OFF;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
                                | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
    RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();

    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_TIM5_CLK_ENABLE();
    __HAL_RCC_TIM8_CLK_ENABLE();
    __HAL_RCC_TIM15_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();

    /* 先写输出锁存，再配置为输出，避免上电毛刺 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_11 | GPIO_PIN_12, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);   /* C 通道方向脚 */

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_11 | GPIO_PIN_12;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5;
    HAL_GPIO_Init(GPIOC, &gpio);

    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOG, &gpio);

    gpio.Pin = GPIO_PIN_5;
    HAL_GPIO_Init(GPIOF, &gpio);

    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOE, &gpio);

    /* TIM1 PWM: PE9/PE11/PE13（PE15 是 TIM1_BKIN，不能做 CH4 输出） */
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF1_TIM1;
    gpio.Pin = GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_13;
    HAL_GPIO_Init(GPIOE, &gpio);

    /* C 通道 PWM: PE5 = TIM15_CH1 */
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF4_TIM15;
    gpio.Pin = GPIO_PIN_5;
    HAL_GPIO_Init(GPIOE, &gpio);

    /* 舵机 PWM: PA2 = TIM5_CH3（主），PA3 = TIM5_CH4（备用，排除插错脚） */
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF2_TIM5;
    gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* ---------------- 编码器输入 ---------------- */
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;

    gpio.Alternate = GPIO_AF1_TIM2;             /* E1: PA0 / PA1 */
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Alternate = GPIO_AF2_TIM3;             /* E2: PA6 / PA7 */
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Alternate = GPIO_AF3_TIM8;             /* E3: PC6 / PC7 */
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOC, &gpio);

    gpio.Alternate = GPIO_AF2_TIM4;             /* E4: PD12 / PD13 */
    gpio.Pin = GPIO_PIN_12 | GPIO_PIN_13;
    HAL_GPIO_Init(GPIOD, &gpio);

#if BMI_USE_BITBANG
    /* 软件 SPI：PB13=SCK、PB15=MOSI 输出；PB14=MISO 输入上拉；模式 3 空闲高 */
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin = GPIO_PIN_13 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);    /* 模式3 SCK 空闲高 */

    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Pin = GPIO_PIN_14;
    HAL_GPIO_Init(GPIOB, &gpio);
#else
    /* 硬件 SPI2：PB13=SCK  PB14=MISO  PB15=MOSI */
    gpio.Pull = GPIO_PULLUP;
    gpio.Alternate = GPIO_AF5_SPI2;
    gpio.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOB, &gpio);
#endif
}

static void MX_TIM1_Init(void)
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

/* 舵机 PWM：TIM5_CH3 / PA2，50Hz，1 个计数 = 1us
 * 注意本工程主频 400MHz，APB1 定时器时钟 200MHz */
static void MX_TIM5_Init(void)
{
    TIM_OC_InitTypeDef oc = {0};

    htim5.Instance = TIM5;
    htim5.Init.Prescaler = 199;             /* 200MHz / 200 = 1MHz */
    htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim5.Init.Period = 19999;              /* 1MHz / 20000 = 50Hz */
    htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim5) != HAL_OK)
    {
        Error_Handler();
    }

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = SERVO_STOP_US;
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

/* C 通道 PWM：TIM15_CH1 / PE5，10kHz（200MHz / 20000） */
static void MX_TIM15_Init(void)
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

/* 把一个定时器配置成 AB 相编码器模式（TI12，四倍频） */
static void encoder_init(TIM_HandleTypeDef *htim, TIM_TypeDef *inst)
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

/* E1=TIM2, E2=TIM3, E3=TIM8, E4=TIM4 */
static void MX_ENC_Init(void)
{
    encoder_init(&htim2, TIM2);
    encoder_init(&htim3, TIM3);
    encoder_init(&htim8, TIM8);
    encoder_init(&htim4, TIM4);
}

/* 周期调用：读计数器，按 16 位回绕累加成 32 位总计数 */
static void Encoder_Poll(void)
{
    uint8_t i;
    uint16_t now;

    for (i = 0; i < 4; i++)
    {
        now = (uint16_t)__HAL_TIM_GET_COUNTER(enc_htim[i]);
        enc_total[i] += (int16_t)(now - enc_last[i]);
        enc_last[i] = now;
    }
}

/* 设置高电平脉宽：500~2500us，1500us 停转 */
static void Servo_SetPulse(uint16_t us)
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

/* 正转 0.5s -> 停 3s -> 反转 0.5s -> 停 3s，重复 10 次 */
static void Servo_TestSequence(void)
{
    uint32_t i;

    for (i = 0; i < SERVO_CYCLES; i++)
    {
        Servo_SetPulse(SERVO_FWD_US);
        HAL_Delay(SERVO_MOVE_MS);
        Servo_SetPulse(SERVO_STOP_US);
        HAL_Delay(SERVO_PAUSE_MS);

        Servo_SetPulse(SERVO_REV_US);
        HAL_Delay(SERVO_MOVE_MS);
        Servo_SetPulse(SERVO_STOP_US);
        HAL_Delay(SERVO_PAUSE_MS);
    }

    Servo_SetPulse(SERVO_STOP_US);
}

static void Error_Handler(void)
{
    while (1)
    {
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        HAL_Delay(100);
    }
}
