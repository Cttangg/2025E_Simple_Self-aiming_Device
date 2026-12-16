#ifndef DISPLAY_H
#define DISPLAY_H

#include "key.h"
#include <stdint.h>

#define DISPLAY_INFO_MAX_LEN 8U

typedef enum
{
  DISPLAY_IDLE = 0,
  DISPLAY_RUN,
  DISPLAY_DONE,
  DISPLAY_FAULT,
  DISPLAY_READY,
  DISPLAY_START,
  DISPLAY_CANCEL,
  DISPLAY_TIMEOUT,
  DISPLAY_STATE_COUNT
} Display_State;

/* 所有接口只从前台调用；统一管理四行屏幕，异步发送期间保留最新待显示状态。 */
void Display_Init(void);
void Display_Task(void);
/* 更新运行状态显示，默认 IDLE；本模块不推断或启动运动。 */
void Display_SetState(Display_State state);
/* 更新第三行左侧通用信息（最多 8 字符，传 NULL 或空串恢复默认 "INFO: --"）。 */
void Display_SetInfo(const char *text);
/* 任务槽位与最后物理按键分开保存；运行中取消不误改所选槽位。 */
void Display_SetTask(uint8_t task_id);
/* 只记录最后按下的 KEY，不选择任务，不再次弹出按键队列。 */
void Display_OnKeyPressed(Key_Id key);

#endif
