#ifndef QUESTIONS_H
#define QUESTIONS_H

#include <stdbool.h>
#include <stdint.h>

/* Q3/Q4阶段退出快照，按时间顺序保存至下次成功启动。 */
enum { ROUTE_NEXT, ROUTE_DONE, ROUTE_TIMEOUT, ROUTE_FAULT, ROUTE_CANCEL };
typedef struct
{
  uint32_t board_ms;
  uint16_t duration_ms;
  int16_t yaw_01deg, rate_01dps, error_01deg, dv_mmps, base_mmps;
  uint8_t phase, reason, bitmap, last_black;
} RouteEvent;

/* 仅停止后读取，圈号由顺序索引除以6再加1得到。 */
const RouteEvent *Question_LogAt(uint8_t index);

/* 接管窗口从零编号，依次为各圈 CB、DA。 */
typedef struct
{
  uint16_t elapsed_ms;
  uint8_t bitmap;
  int8_t error_mm;
  int16_t yaw_01deg, rate_01dps, dv_mmps, base_mmps, left_mmps, right_mmps;
} TrackTrace;
void Question_TraceTask(void);
const TrackTrace *Question_TraceAt(uint8_t window, uint8_t index);

/* Q4复用Q3路线，跨圈由任务层计数。
 * Start初始化并返回是否可启动；Task每轮前台调用一次，
 * 禁止阻塞。Stop仅清理本题状态，电机停机由task_app统一负责。
 * 运行中调用TaskApp_NodeReached/Complete/Fault报告事件。 */
bool Question1_Start(void);
void Question1_Task(void);
void Question1_Stop(void);
bool Question2_Start(void);
void Question2_Task(void);
void Question2_Stop(void);
bool Question3_Start(void);
void Question3_Task(void);
void Question3_Stop(void);
bool Question4_Start(void);
void Question4_Task(void);
void Question4_Stop(void);

#endif
