#ifndef HEADING_HOLD_H
#define HEADING_HOLD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  HEADING_HOLD_IDLE = 0,
  HEADING_HOLD_RUNNING,
  HEADING_HOLD_FAULT,
  HEADING_HOLD_DONE,
  HEADING_HOLD_TIMEOUT
} HeadingHold_State;

typedef struct
{
  int16_t error_01deg;  /* 运行态为误差，定角测试为剩余转角，空闲态为当前角；单位0.1° */
  int16_t rate_01dps;   /* 当前偏航角速度，单位 0.1 °/s，逆时针为正 */
  int16_t dv_mmps;      /* 当前差速输出，单位 mm/s，左轮加、右轮减 */
  int16_t base_mmps;    /* 当前降速后基准车速，单位 mm/s */
  uint8_t state;        /* HeadingHold_State */
} HeadingHold_Status;

typedef struct
{
  uint16_t elapsed_ms;
  int16_t target_01deg, yaw_01deg, rate_01dps, dv_mmps, base_mmps;
  uint8_t state; /* 0空闲，1直行，2阶跃，3结束，4取消，5故障 */
} HeadingStep_Status;

/* 专用阶跃参数只保存在 RAM，独立于正式航向控制。 */
bool HeadingStep_Start(int32_t cruise_mmps, int32_t angle_deg);
bool HeadingStep_Active(void);
bool HeadingStep_SetGains(int32_t kp_milli, int32_t kd_milli);
bool HeadingStep_SetLimits(int32_t step_mmps, int32_t floor_mmps);
const HeadingStep_Status *HeadingStep_StatusView(void);

/* 前台启动陀螺仪航向闭环（无限时，需先完成上电 2 s 静止校准）；rel_deg 范围 -180..180。 */
bool HeadingHold_Start(int32_t cruise_mmps, int32_t rel_deg);
/* 前台连续接管：先释放原外环，保留PI、底盘差速及当前轮速目标，下一控制拍更新。
 * target_mdeg为IMU航向乘HEADING_YAW_SIGN后的绝对角，范围±180000毫度；
 * initial_base_mmps为交接基速，范围(0, cruise_mmps]。 */
bool HeadingHold_TakeOver(int32_t cruise_mmps, int32_t target_mdeg, int32_t initial_base_mmps);
/* 前进行驶中只切换目标，角度相对本次Start时的方向，不相对切换瞬间。
 * 保留原巡航速度、速度PI和差速进度；不重新启动或清零IMU。 */
bool HeadingHold_SetRelativeTarget(int32_t rel_deg);
/* C/D 入弧修正，降低本段基速和内轮下限。切换目标或重新启动时恢复。 */
bool HeadingHold_SetTightAbsoluteTarget(int32_t target_mdeg);
bool HeadingHold_SetTightRelativeTarget(int32_t rel_deg);
/* 同上，仅以绝对航向给定目标；单位、符号和范围与TakeOver的target_mdeg相同。 */
bool HeadingHold_SetAbsoluteTarget(int32_t target_mdeg);
/* 按现有IMU累计相对转角原地旋转，正数逆时针，负数顺时针。
 * angle_deg为非零整数，范围-1080..1080，达到目标后停止；不修改IMU算法。 */
bool HeadingHold_StartTurn(int32_t angle_deg);

/* 仅释放航向外环控制权，不主动修改电机输出。 */
void HeadingHold_Stop(void);

/* 在线设置航向 PD 增益：kp_milli 范围 0..20000，kd_milli 范围 0..2000。 */
bool HeadingHold_SetGains(int32_t kp_milli, int32_t kd_milli);

/* 主循环前台调用：每 5 ms 按最新姿态更新差速并下发左右轮目标速度。 */
void HeadingHold_Task(void);

/* 读取最新状态快照（空闲态输出实时航向角与角速度供 scope 4 核对极性）。 */
void HeadingHold_GetStatus(HeadingHold_Status *out);

#ifdef __cplusplus
}
#endif

#endif /* HEADING_HOLD_H */
