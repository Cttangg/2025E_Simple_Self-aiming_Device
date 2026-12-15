#ifndef HEADING_HOLD_CONFIG_H
#define HEADING_HOLD_CONFIG_H

/* 独立陀螺仪航向闭环参数（IMU采样500 Hz，外环200 Hz，与灰度外环互斥）。 */
#define HEADING_PERIOD_MS 5U          /* 外环控制周期（ms），使用最新IMU样本 */
#define HEADING_YAW_SIGN 1            /* 实车核对：逆时针转车头 yaw 应增大，否则改 -1 */
#define HEADING_KP_MILLI 12000        /* 航向比例：ω_cmd[°/s] = 12.0 × e[°] */
#define HEADING_BASE_MIN_MMPS 350     /* 前进航向闭环降速下限，低速指令优先 */
#define HEADING_KD_MILLI 200          /* 角速度阻尼：0.2 × ω_z[°/s] */
#define HEADING_SLOW_PER_DEG 10       /* 大航向误差降速：每度误差降低基速（mm/s） */
#define HEADING_TURN_WHEEL_LIMIT_MMPS 50 /* 定角测试单轮最大速度，允许反向 */
#define HEADING_TURN_MAX_DEG 1080       /* 单次最多三圈，便于外部标定 */
#define HEADING_TURN_TOLERANCE_MDEG 500 /* 目标误差0.5度以内 */
#define HEADING_TURN_STOP_RATE_MDPS 3000 /* 同时要求角速度不超过3度/秒 */
#define HEADING_TURN_SETTLE_MS 100U     /* 满足角度和角速度条件持续100ms后停止输出 */
#define HEADING_TURN_TIMEOUT_BASE_MS 5000U
#define HEADING_TURN_TIMEOUT_PER_DEG_MS 50U

#endif /* HEADING_HOLD_CONFIG_H */
