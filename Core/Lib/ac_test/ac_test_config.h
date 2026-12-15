#ifndef AC_TEST_CONFIG_H
#define AC_TEST_CONFIG_H

/* 初始车头沿AB朝B，采用当前实测AC相对方向-37度。
 * 前进转向存在横向偏移，保持该航向不代表精确沿AC直线或到达C。 */
#define AC_TEST_REL_DEG (-37)
#define AC_TEST_CRUISE_MMPS 600
#define AC_TEST_TIMEOUT_MS 10000U
#define AC_TEST_CORRECTION_REL_DEG 35 /* 修正目标为初始AB方向左偏35度 */
#define AC_TEST_ENTRY_TURN_DEG 30 /* 捕线后沿修正方向转过此角度，才允许接管 */
#define AC_TEST_CORRECTION_TIMEOUT_MS 2000U

#endif
