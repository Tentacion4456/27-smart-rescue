/**
 * @file    bsp_spi.c
 * @brief   SPI2 初始化（BMI088 六轴），从 main.c 的 MX_SPI2_Init 拆分
 */
#include "bsp.h"

SPI_HandleTypeDef hspi2;   /* BMI088: SPI2 = PB13/PB14/PB15 */

/**
 * @brief 配置 SPI2 为主机模式，供 BMI088 读写。
 *
 * 关键点：HSI 模式下 PLL 关闭，SPI123 默认内核时钟（PLL1Q）为 0，
 * 必须先把 SPI123SEL 切到 per_ck（HSI 64MHz），否则 BMI088 无法通信。
 */
void BSP_SPI2_Init(void)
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
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;  /* 64MHz/128 = 500kHz */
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
