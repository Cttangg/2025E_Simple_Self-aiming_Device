#include "display.h"
#include "task_app.h"
#include "oled.h"
#include "icm45686.h"
#include "imu_attitude.h"
#include "main.h"
#include <string.h>

enum { IMU_CALIBRATING = 0, IMU_READY, IMU_ERROR, IMU_UNKNOWN };
static const char g_state_names[][8] = {"IDLE", "RUN", "DONE", "FAULT", "READY", "START", "CANCEL", "TIMEOUT"};
static const char g_path_names[][3] = {"--", "AB", "AC", "BC", "CB", "CD", "BD", "DA"};
static uint8_t g_imu, g_state, g_path, g_task, g_key;
static bool g_dirty, g_polled;
static uint32_t g_last_poll_ms;
static uint32_t g_last_timer_ms;

/* 固定七列，含前导空格，覆盖上一帧的高位数字。 */
static void format_timer(char text[8], uint32_t ms)
{
  uint32_t cs = ms / 10U;
  if (cs > 99999U) { cs = 99999U; }
  text[0] = cs >= 10000U ? (char)('0' + cs / 10000U) : ' ';
  text[1] = cs >= 1000U ? (char)('0' + cs / 1000U % 10U) : ' ';
  text[2] = (char)('0' + cs / 100U % 10U);
  text[3] = '.';
  text[4] = (char)('0' + cs / 10U % 10U);
  text[5] = (char)('0' + cs % 10U);
  text[6] = 's';
  text[7] = '\0';
}

static void put_text(char line[17], const char *text)
{
  memset(line, ' ', 16U);
  for (unsigned i = 0U; i < 16U && text[i] != '\0'; ++i)
  {
    line[i] = text[i];
  }
  line[16] = '\0';
}

void Display_Init(void)
{
  g_imu = IMU_UNKNOWN;
  g_state = DISPLAY_IDLE;
  g_path = DISPLAY_PATH_NONE;
  g_task = 0U;
  g_key = 0U;
  g_dirty = true;
  g_polled = false;
}

void Display_SetState(Display_State state)
{
  if ((unsigned)state < DISPLAY_STATE_COUNT && g_state != (uint8_t)state)
  {
    g_state = (uint8_t)state;
    g_dirty = true;
  }
}

void Display_SetPath(Display_Path path)
{
  if ((unsigned)path < DISPLAY_PATH_COUNT && g_path != (uint8_t)path)
  {
    g_path = (uint8_t)path;
    g_dirty = true;
  }
}

void Display_SetTask(uint8_t question)
{
  if (question <= KEY_COUNT && g_task != question)
  {
    g_task = question;
    g_dirty = true;
  }
}

void Display_OnKeyPressed(Key_Id key)
{
  if ((unsigned)key < KEY_COUNT && g_key != (uint8_t)(key + 1U))
  {
    g_key = (uint8_t)(key + 1U);
    g_dirty = true;
  }
}

void Display_Task(void)
{
  uint32_t now = HAL_GetTick();
  if (!g_polled || (uint32_t)(now - g_last_poll_ms) >= 100U)
  {
    Icm45686_Status device;
    Icm45686_GetStatus(&device);
    uint8_t imu = !device.initialized ? IMU_ERROR :
        (ImuAttitude_IsCalibrated() ? IMU_READY : IMU_CALIBRATING);
    g_polled = true;
    g_last_poll_ms = now;
    if (imu != g_imu)
    {
      g_imu = imu;
      g_dirty = true;
    }
  }
  if (!OLED_IsReady())
  {
    /* 初始化或重新初始化完成后恢复完整状态页。 */
    g_dirty = true;
    return;
  }
  bool timer_due = g_state == DISPLAY_RUN && (uint32_t)(now - g_last_timer_ms) >= 100U;
  if ((!g_dirty && !timer_due) || OLED_IsBusy())
  {
    return;
  }

  TaskApp_Status task;
  TaskApp_GetStatus(&task);
  char timer[8];
  format_timer(timer, task.elapsed_ms);
  if (!g_dirty)
  {
    /* 只有时间变化时，更新第三行第10～16列。忙时保留刷新请求。 */
    if (OLED_ShowString(3U, 10U, timer, 2U) == OLED_OK) { g_last_timer_ms = now; }
    return;
  }

  char lines[4][17];
  put_text(lines[0], g_imu == IMU_READY ? "IMU: READY" :
      (g_imu == IMU_ERROR ? "IMU: ERROR" : "IMU: CALIBRATING"));
  put_text(lines[1], "STATE: ");
  memcpy(&lines[1][7], g_state_names[g_state], strlen(g_state_names[g_state]));
  put_text(lines[2], "PATH: ");
  memcpy(&lines[2][6], g_path_names[g_path], 2U);
  memcpy(&lines[2][9], timer, 7U);
  put_text(lines[3], "TASK: -- KEY:--");
  if (g_task != 0U)
  {
    lines[3][6] = 'H';
    lines[3][7] = (char)('0' + g_task);
  }
  if (g_task == 4U && task.target_laps != 0U)
  {
    uint8_t lap = task.completed_laps;
    if (g_state == DISPLAY_RUN && lap < task.target_laps) { ++lap; }
    memcpy(&lines[3][9], "LAP:0/0", 7U);
    lines[3][13] = (char)('0' + lap);
    lines[3][15] = (char)('0' + task.target_laps);
  }
  else if (g_key != 0U)
  {
    lines[3][13] = 'K';
    lines[3][14] = (char)('0' + g_key);
  }
  /* 驱动同步复制64字节文本，返回后栈缓冲可立即复用。 */
  if (OLED_ShowFourLines(lines[0], lines[1], lines[2], lines[3]) == OLED_OK)
  {
    g_dirty = false;
    g_last_timer_ms = now;
  }
}
