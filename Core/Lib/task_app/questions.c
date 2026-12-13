#include "questions.h"
#include "questions_config.h"
#include "task_app.h"
#include "display.h"
#include "grayscale.h"
#include "heading_hold.h"
#include "main.h"

static uint32_t g_q1_start_ms;

bool Question1_Start(void)
{
  /* 待启动时应已越过A附近黑线；不在黑线上启动车辆。 */
  if (!Grayscale_IsAllWhite(Grayscale_Read()) ||
      !HeadingHold_Start(QUESTION1_CRUISE_MMPS, 0))
  {
    return false;
  }
  g_q1_start_ms = HAL_GetTick();
  Display_SetPath(DISPLAY_PATH_AB);
  return true;
}

void Question1_Task(void)
{
  /* 按用户要求使用归一化原始位图：任一路见黑立即停止，不等待3拍表决。 */
  if (!Grayscale_IsAllWhite(Grayscale_Read()))
  {
    TaskApp_Complete();
    return;
  }
  HeadingHold_Status heading;
  HeadingHold_GetStatus(&heading);
  if (heading.state != HEADING_HOLD_RUNNING)
  {
    TaskApp_Fault();
    return;
  }
  if ((uint32_t)(HAL_GetTick() - g_q1_start_ms) >= QUESTION1_TIMEOUT_MS)
  {
    TaskApp_Timeout();
  }
}

void Question1_Stop(void)
{
  g_q1_start_ms = 0U;
}

bool Question2_Start(void)
{
  /* TODO：Q2初始化，实现后返回true。 */
  return false;
}

void Question2_Task(void)
{
  /* TODO：Q2非阻塞路线推进。 */
}

void Question2_Stop(void)
{
  /* TODO：清理Q2状态。 */
}

bool Question3_Start(void)
{
  /* TODO：Q3初始化，实现后返回true。 */
  return false;
}

void Question3_Task(void)
{
  /* TODO：Q3非阻塞路线推进。 */
}

void Question3_Stop(void)
{
  /* TODO：清理Q3状态。 */
}

bool Question4_Start(void)
{
  /* TODO：Q4初始化，实现后返回true。 */
  return false;
}

void Question4_Task(void)
{
  /* TODO：Q4非阻塞路线推进。 */
}

void Question4_Stop(void)
{
  /* TODO：清理Q4状态。 */
}
