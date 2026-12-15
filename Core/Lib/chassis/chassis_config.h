#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* 底盘公共执行参数（手工测量：轮厚 26 mm，外侧距 106 mm，轮距中心距 B = 80 mm）。 */
#define CHASSIS_CRUISE_MMPS 600        /* 默认巡航车速（mm/s） */
#define CHASSIS_CRUISE_MIN_MMPS 200    /* 最低允许巡航车速（mm/s） */
#define CHASSIS_CRUISE_MAX_MMPS 800    /* 最高允许巡航车速（mm/s） */
#define CHASSIS_BASE_MIN_MMPS 300      /* 大偏差降速后的最低基准车速（mm/s） */
#define CHASSIS_WHEEL_MIN_MMPS 100     /* 单轮最低正向目标速度：保持正向前馈全量区，禁止零/反转 */
#define CHASSIS_DV_MAX_MMPS 250        /* 最大单边差速幅值（mm/s） */
#define CHASSIS_TIGHT_WHEEL_MIN_MMPS 50 /* 仅小半径修正允许的内轮下限 */
#define CHASSIS_DV_STEP_MMPS 20        /* 每 5 ms 周期差速最大变化步长（mm/s） */
#define CHASSIS_MILLI_PER_MMPS_X100 3428 /* target_milli = mmps * 3428 / 100 */
#define CHASSIS_HALF_TRACK_MM 40       /* 半轮距 B / 2 = 40 mm */
#define CHASSIS_TURN_MAX_MMPS 100      /* 原地测试允许的单轮速度上限；与前进模式分开 */

#endif /* CHASSIS_CONFIG_H */
