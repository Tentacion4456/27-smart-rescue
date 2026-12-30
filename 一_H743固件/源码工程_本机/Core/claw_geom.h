/**
 * @file    claw_geom.h
 * @brief   爪内多边形几何（实测标定形状）
 *
 * 从 main.c 抽出。爪内范围由 PC 端标定工具
 * （爪内范围标定/claw_zone_tool.py）在 640x360 画面上点出轮廓，
 * 再按 K230_PixelToGround() 相同的地面单应性换算成车前地面 mm 坐标：
 * x 右正、y 前正，原点在车头中轴线与车头交点。
 * 两张表分别是闭爪 / 开爪状态下的爪内区域，顶点沿多边形一周排列，首点不重复。
 */
#ifndef __CLAW_GEOM_H__
#define __CLAW_GEOM_H__

#include <stdint.h>

#define CLAW_POLY_N 10u

/* 闭爪 / 开爪爪内多边形（车前地面 mm）。其它模块只读，勿改写。 */
extern const float claw_poly_closed[CLAW_POLY_N][2];
extern const float claw_poly_open[CLAW_POLY_N][2];

/**
 * @brief 点是否在爪内多边形里。
 * @param margin > 0 要求离边界至少 margin（更严）；< 0 允许超出边界 |margin|（更宽松）
 */
uint8_t Claw_InPoly(const float poly[CLAW_POLY_N][2], float x, float y, float margin);

/** 闭爪时车停下的目标深度 mm（闭爪多边形的最浅/最深中点） */
float Claw_StopDepth(void);

/** 停车深度处闭爪区域较窄一侧的半宽：「一定能进爪」的横向半宽 */
float Claw_InHalf(void);

/** 停车深度处闭爪区域较宽一侧的半宽：判断「蓝色会不会被夹住」的基准 */
float Claw_GrabHalf(void);

#endif /* __CLAW_GEOM_H__ */
