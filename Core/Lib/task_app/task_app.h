#ifndef TASK_APP_H
#define TASK_APP_H

#include "key.h"
#include <stdbool.h>

typedef enum
{
  TASK_APP_IDLE = 0,
  TASK_APP_READY,
  TASK_APP_STARTING,
  TASK_APP_RUNNING,
  TASK_APP_COMPLETING,
  TASK_APP_CANCELLING,
  TASK_APP_FAULT
} TaskApp_State;

typedef enum
{
  TASK_APP_ERROR_NONE = 0,
  TASK_APP_ERROR_IMU,
  TASK_APP_ERROR_START_REJECTED,
  TASK_APP_ERROR_ROUTE,
  TASK_APP_ERROR_TIMEOUT
} TaskApp_Error;

typedef struct
{
  uint8_t state;
  uint8_t question; /* 0未选择，1～4对应题号 */
  uint8_t error;
  uint8_t target_laps, completed_laps;
  uint32_t last_lap_ms;
  uint32_t elapsed_ms; /* 从起跑到任务结束的累计用时，不含启动及结束提示 */
} TaskApp_Status;

/* 均为前台接口；按键仍由DebugSerial唯一消费并转发。 */
void TaskApp_Init(void);
void TaskApp_Task(void);
void TaskApp_OnKeyEvent(const Key_Event *event);
void TaskApp_GetStatus(TaskApp_Status *out);
/* 串口独立启动Q4，圈数只对本次生效。 */
bool TaskApp_StartQ4(int32_t laps);
/* Q3/Q4在DA出弧时调用一次，返回是否已跑完。 */
bool TaskApp_LapReached(uint32_t now);
/* 路线层事件：节点提示不停车；完成/故障立即停机再提示。 */
void TaskApp_NodeReached(void);
void TaskApp_Complete(void);
void TaskApp_Fault(void);
void TaskApp_Timeout(void);
/* 串口已接管控制时解除任务所有权，不改变新电机目标；Stop钩子只清理路线状态。 */
void TaskApp_Release(void);
/* 手动LED/蜂鸣器命令撤销自动提示；若尚在启动提示则撤销待启动动作。 */
void TaskApp_ManualIndicators(void);

#endif
