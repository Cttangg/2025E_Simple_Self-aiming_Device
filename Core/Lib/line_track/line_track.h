#ifndef LINE_TRACK_H
#define LINE_TRACK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  LINE_TRACK_IDLE = 0,
  LINE_TRACK_RUNNING,
  LINE_TRACK_LOST,
  LINE_TRACK_WIDE,
  LINE_TRACK_FAULT
} LineTrack_State;

typedef enum
{
  LINE_ENTRY_FREE,
  LINE_ENTRY_LEFT,
  LINE_ENTRY_RIGHT
} LineTrack_Entry;

typedef struct
{
  int16_t error_01mm;  /* 当前横向位置误差，单位 0.1 mm，右偏为正 */
  int16_t dv_mmps;     /* 当前差速输出，单位 mm/s，左轮加、右轮减 */
  int16_t base_mmps;   /* 当前降速后基准车速，单位 mm/s */
  uint8_t bitmap;      /* 经 3 拍多数表决后的灰度位图，bit0 为最左 */
  uint8_t state;       /* LineTrack_State */
} LineTrack_Status;

/* 前台启动纯灰度循迹（无限时，需手动停机或触发保护停机）；任意状态可重入。 */
bool LineTrack_Start(int32_t cruise_mmps);
/* 前台连续接管：调用者先释放原外环，保留当前电机目标及差速，不重新启用PI。
 * initial_base_mmps为交接时基速，首次5ms控制拍后按循迹误差调整。 */
bool LineTrack_TakeOver(int32_t cruise_mmps, int32_t initial_base_mmps, LineTrack_Entry entry);

/* 仅释放外环控制权，不主动修改电机输出。 */
void LineTrack_Stop(void);

/* 在线设置外环 PD 增益：kp_milli 范围 0..50000，kd_ms 范围 0..2000。 */
bool LineTrack_SetGains(int32_t kp_milli, int32_t kd_ms);

/* SysTick 1 ms 节拍调用：始终采样表决刷新位图与位置，运行态累计均值。 */
void LineTrack_Tick1ms(void);

/* 主循环前台调用：每 5 ms 更新一次 PD 差速并下发左右轮目标速度。 */
void LineTrack_Task(void);

/* 读取最新状态快照（空闲态也可用于 scope 3 实时观测位图与误差）。 */
void LineTrack_GetStatus(LineTrack_Status *out);

/* Q3/Q4出弧诊断。第20号样本为路线实际读到的全白帧，后续采样跨控制器切换。 */
#define GRAY_LOG_PRE 20U
#define GRAY_LOG_SIZE 100U
#define GRAY_LOG_WINDOWS 8U
typedef struct
{
  uint8_t raw, voted;
} GraySample;
void LineTrack_ResetLog(void);
void LineTrack_GetArcStatus(LineTrack_Status *out);
uint8_t LineTrack_WindowCount(void);
const volatile GraySample *LineTrack_Window(uint8_t index);

#ifdef __cplusplus
}
#endif

#endif /* LINE_TRACK_H */
