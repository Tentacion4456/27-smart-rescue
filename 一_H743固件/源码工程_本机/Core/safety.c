/**
 * @file    safety.c
 * @brief   安全区几何与禁区判定（从 main.c 逐字搬移）
 */
#include "Core/safety.h"

static uint8_t Safe_InRect(float x, float y,
                           float x0, float x1, float y0, float y1)
{
    return ((x >= x0) && (x <= x1) && (y >= y0) && (y <= y1)) ? 1u : 0u;
}

/* 目标是否位于红/蓝安全区内（带少量余量，防止边界误差） */
uint8_t Safe_TargetInSafeZone(float x, float y)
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
uint8_t Safe_InOpponentGuard(float x, float y)
{
    float g = SAFE_ZONE_GUARD_MM;

    return Safe_InRect(x, y,
                       OPP_ZONE_X_MIN - g, OPP_ZONE_X_MAX + g,
                       OPP_ZONE_Y_MIN - g, OPP_ZONE_Y_MAX + g);
}

float Safe_OppCenterDist2(float x, float y)
{
    float dx = x - OPP_ZONE_CX;
    float dy = y - OPP_ZONE_CY;
    return dx * dx + dy * dy;
}
