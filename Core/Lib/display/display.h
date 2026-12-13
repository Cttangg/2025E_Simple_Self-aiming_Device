#ifndef DISPLAY_H
#define DISPLAY_H

#include "key.h"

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

typedef enum
{
  DISPLAY_PATH_NONE = 0,
  DISPLAY_PATH_AB,
  DISPLAY_PATH_AC,
  DISPLAY_PATH_BC,
  DISPLAY_PATH_CB,
  DISPLAY_PATH_CD,
  DISPLAY_PATH_BD,
  DISPLAY_PATH_DA,
  DISPLAY_PATH_COUNT
} Display_Path;

/* 所有接口只从前台调用；统一管理四行屏幕，异步发送期间保留最新待显示状态。 */
void Display_Init(void);
void Display_Task(void);
/* 为上层路线状态机预留，默认IDLE和--；本模块不推断或启动运动。 */
void Display_SetState(Display_State state);
void Display_SetPath(Display_Path path);
/* 题号与最后物理按键分开保存；运行中取消不能误改所选题号。 */
void Display_SetTask(uint8_t question);
/* 只记录最后按下的KEY，不选择题号，不再次弹出按键队列。 */
void Display_OnKeyPressed(Key_Id key);

#endif
