#ifndef LINE_TRACK_CONFIG_H
#define LINE_TRACK_CONFIG_H

/* 纯灰度循迹外环参数（手工测量：前视距 L = 182.2 mm，灯珠间距 10 mm，轮距 B = 80 mm）。
 * 位置单位 0.1 mm；bit0 为车头最左，bit7 为车头最右，误差 e > 0 表示黑线偏右。
 * 线性化模型：s^2 + (2*Kp*L/B)*s + 2*Kp*v/B，长前视自带阻尼，故默认 Kd = 0。
 */
#define LINE_TRACK_PERIOD_MS 5U
#define LINE_TRACK_ENTRY_GUARD_MS 300U  /* 修正接管后暂禁反向差速，0关闭 */
#define LINE_TRACK_ENTRY_MIN_MS 150U    /* 方向限制初期保持弧段转向 */
#define LINE_TRACK_ENTRY_MIN_DV_MMPS 40 /* 最小差速幅值，设为0仅限制方向 */
#define LINE_TRACK_PITCH_01MM 100        /* 灯珠间距 10 mm（单位 0.1 mm） */
#define LINE_TRACK_WIDE_COUNT 5U         /* 连续亮灯 >= 5 视为过宽/交叉 */
#define LINE_TRACK_EDGE_01MM 200         /* 丢线前 |e| >= 20 mm 视为侧边偏出 */
#define LINE_TRACK_LOST_HOLD_01MM 450    /* 侧边丢线时锁存的误差（45 mm） */
#define LINE_TRACK_LOST_TIMEOUT_MS 300U  /* 连续丢线超时停机时间（ms） */
#define LINE_TRACK_WIDE_TIMEOUT_MS 100U  /* 连续过宽超时停机时间（ms） */
#define LINE_TRACK_KP_MILLI 4000         /* 差速比例：Δv[mm/s] 每 mm 误差 × 1000 */
#define LINE_TRACK_KD_MS 0               /* 差速微分：Δv = Kd[ms]/1000 × de/dt[mm/s] */
#define LINE_TRACK_SLOW_PER_MM 4         /* 每 mm 误差降低基速（mm/s） */

#endif /* LINE_TRACK_CONFIG_H */
