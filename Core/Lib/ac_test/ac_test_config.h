#ifndef AC_TEST_CONFIG_H
#define AC_TEST_CONFIG_H

/* 初始车头沿AB朝B，采用当前实测AC相对方向-37度。
 * 前进转向存在横向偏移，保持该航向不代表精确沿AC直线或到达C。 */
#define AC_TEST_REL_DEG (-37)
#define AC_TEST_CRUISE_MMPS 600
#define AC_TEST_TIMEOUT_MS 10000U
#define AC_TEST_CORRECTION_REL_DEG 20 /* 修正目标为初始AB方向左偏20度 */
#define AC_TEST_TRACK_ENTRY_MASK 0x3CU /* 中间四路PIN2～PIN5任一路见黑 */
#define AC_TEST_ENTRY_TURN_DEG 20 /* 捕线后沿修正方向转过此角度，才允许中央接管 */
#define AC_TEST_CORRECTION_TIMEOUT_MS 2000U

#endif
