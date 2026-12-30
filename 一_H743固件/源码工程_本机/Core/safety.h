/**
 * @file    safety.h
 * @brief   安全区几何与禁区判定
 *
 * 从 main.c 的「安全区限制」段抽出。场地安全区几何（世界坐标 mm）：
 *   红色安全区：x 1200~1800，y 0~400
 *   蓝色安全区：x 1200~1800，y 2600~3000
 *
 * ① 不得进入对方阵营安全区：在 Track_DriveXY 中预测下一周期位置，若将从外侧
 *    进入对方安全区（外扩 SAFE_ZONE_GUARD_MM 的保护带）则直接停车；
 * ② 不得选取安全区内的目标：在 Group_Capture 中把落入红/蓝安全区
 *    （外扩 SAFE_ZONE_TARGET_MARGIN_MM）的目标过滤掉。
 */
#ifndef __SAFETY_H__
#define __SAFETY_H__

#include <stdint.h>
#include "Core/match_config.h"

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

/** 目标是否位于红/蓝安全区内（带少量余量，防止边界误差） */
uint8_t Safe_TargetInSafeZone(float x, float y);

/** 点是否位于对方阵营安全区保护带内 */
uint8_t Safe_InOpponentGuard(float x, float y);

/** 到对方安全区中心的距离平方（用于判断是否在向区内移动） */
float Safe_OppCenterDist2(float x, float y);

#endif /* __SAFETY_H__ */
