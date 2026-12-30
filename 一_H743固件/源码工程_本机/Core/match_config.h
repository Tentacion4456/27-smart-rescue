/**
 * @file    match_config.h
 * @brief   比赛抽签配置（编译期开关）
 *
 * 从 main.c 抽出，供 safety.h 与 main.c 共用（OPP_ZONE_* 需要 MATCH_TEAM_BLUE）。
 * NAV_START_* 等派生量仍留在 main.c 中。
 */
#ifndef __MATCH_CONFIG_H__
#define __MATCH_CONFIG_H__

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

#endif /* __MATCH_CONFIG_H__ */
