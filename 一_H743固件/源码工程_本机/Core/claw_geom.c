/**
 * @file    claw_geom.c
 * @brief   爪内多边形几何（从 main.c 逐字搬移）
 */
#include "Core/claw_geom.h"
#include <math.h>

const float claw_poly_closed[CLAW_POLY_N][2] = {
    {  64.7f,  49.0f }, {  33.4f,  31.0f }, { -27.0f,  31.2f }, { -57.7f,  49.4f },
    { -58.0f,  50.8f }, { -53.8f,  79.7f }, { -34.4f, 100.5f }, {  43.0f, 100.2f },
    {  61.8f,  79.3f }, {  65.0f,  50.4f }
};

const float claw_poly_open[CLAW_POLY_N][2] = {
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

uint8_t Claw_InPoly(const float poly[CLAW_POLY_N][2], float x, float y, float margin)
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
float Claw_StopDepth(void)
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

/* 停车深度处闭爪区域较窄一侧的半宽：「一定能进爪」的横向半宽 */
float Claw_InHalf(void)
{
    float lo;
    float hi;

    Claw_XRangeAt(claw_poly_closed, Claw_StopDepth(), &lo, &hi);
    return (hi < -lo) ? hi : -lo;
}

/* 停车深度处闭爪区域较宽一侧的半宽：判断「蓝色会不会被夹住」的基准 */
float Claw_GrabHalf(void)
{
    float lo;
    float hi;

    Claw_XRangeAt(claw_poly_closed, Claw_StopDepth(), &lo, &hi);
    return (hi > -lo) ? hi : -lo;
}
