#ifndef TASK_APP_H
#define TASK_APP_H

#include "key.h"
#include <stdbool.h>
#include <stdint.h>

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
  TASK_APP_ERROR_FAULT,
  TASK_APP_ERROR_TIMEOUT
} TaskApp_Error;

typedef struct
{
  uint8_t state;
  uint8_t task_id;     /* 0 未选择，1～KEY_COUNT 对应任务槽位 */
  uint8_t error;
  uint32_t elapsed_ms; /* 从启动执行到任务结束的累计用时，不含启动及结束提示 */
} TaskApp_Status;

typedef struct
{
  bool (*start)(void);
  void (*task)(void);
  void (*stop)(void);
} TaskApp_Hooks;

/* 均为前台接口；按键仍由 DebugSerial 唯一消费并转发。 */
void TaskApp_Init(void);
void TaskApp_Task(void);
void TaskApp_OnKeyEvent(const Key_Event *event);
void TaskApp_GetStatus(TaskApp_Status *out);
/* 注册或注销指定任务槽位（1～KEY_COUNT）的回调；未注册槽位启动时返回拒绝。 */
bool TaskApp_Register(uint8_t task_id, const TaskApp_Hooks *hooks);
/* 任务层事件：节点提示不停车；完成/故障/超时立即停机再提示。 */
void TaskApp_NodeReached(void);
void TaskApp_Complete(void);
void TaskApp_Fault(void);
void TaskApp_Timeout(void);
/* 串口已接管控制时解除任务所有权，不改变新电机目标；stop 钩子只清理任务内部状态。 */
void TaskApp_Release(void);
/* 手动 LED/蜂鸣器命令撤销自动提示；若尚在启动提示则撤销待启动动作。 */
void TaskApp_ManualIndicators(void);

#endif
