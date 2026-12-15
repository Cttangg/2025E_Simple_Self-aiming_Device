#ifndef BD_TEST_CONFIG_H
#define BD_TEST_CONFIG_H

#include "ac_test_config.h"

/* C点车头沿A→B方向建立0度；只测试CB→BD及可选的D点镜像修正。 */
#define BD_TEST_CRUISE_MMPS 600
#define BD_FIX_REL_DEG (-142)
#define ARC_TEST_CAPTURE_GUARD_MS 500U /* 出弧后暂时忽略残留黑线，与Q4对齐 */
#define BD_TEST_REL_DEG (-143) /* 180度镜像后的BD方向：180-(-37)，归一化为-143 */
#define BD_TEST_CORRECTION_REL_DEG 135 /* 按 AC 修正目标 +45 度镜像 */
#define BD_TEST_ENTRY_TIMEOUT_MS 2500U
#define BD_TEST_ARC_TIMEOUT_MS 4000U
#define BD_TEST_STRAIGHT_TIMEOUT_MS 3500U

#endif
