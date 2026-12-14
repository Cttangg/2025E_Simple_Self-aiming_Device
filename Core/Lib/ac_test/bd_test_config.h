#ifndef BD_TEST_CONFIG_H
#define BD_TEST_CONFIG_H

/* C点车头沿A→B方向建立0度；只测试CB→BD及可选的D点镜像修正。 */
#define BD_TEST_CRUISE_MMPS 600
#define BD_TEST_REL_DEG (-143) /* 180度镜像后的BD方向：180-(-37)，归一化为-143 */
#define BD_TEST_CORRECTION_REL_DEG 160 /* D点镜像修正：180-20 */
#define BD_TEST_ENTRY_TIMEOUT_MS 2500U
#define BD_TEST_ARC_TIMEOUT_MS 4000U
#define BD_TEST_STRAIGHT_TIMEOUT_MS 3500U

#endif
