#include "display.h"
#include "task_app.h"
#include "oled.h"
#include "icm45686.h"
#include "imu_attitude.h"
#include "main.h"
#include <string.h>

enum
{
  IMU_CALIBRATING = 0,
  IMU_READY,
  IMU_ERROR,
  IMU_UNKNOWN
};

static const char g_state_names[][8] = {
  "IDLE", "RUN", "DONE", "FAULT", "READY", "START", "CANCEL", "TIMEOUT"
};
static uint8_t g_imu, g_state, g_task, g_key;
static char g_info[DISPLAY_INFO_MAX_LEN + 1U];
static bool g_dirty, g_polled;
static uint32_t g_last_poll_ms;
static uint32_t g_last_timer_ms;

/* 固定七列，含前导空格，覆盖上一帧的高位数字。 */
static void format_timer(char text[8], uint32_t ms)
{
  uint32_t cs = ms / 10U;
  if (cs > 99999U)
  {
    cs = 99999U;
  }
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
  g_task = 0U;
  g_key = 0U;
  memcpy(g_info, "INFO: --", DISPLAY_INFO_MAX_LEN + 1U);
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

void Display_SetInfo(const char *text)
{
  char next[DISPLAY_INFO_MAX_LEN + 1U];
  const char *src = (text != NULL && text[0] != '\0') ? text : "INFO: --";
  unsigned i = 0U;
  while (i < DISPLAY_INFO_MAX_LEN && src[i] != '\0')
  {
    next[i] = src[i];
    ++i;
  }
  next[i] = '\0';
  if (strcmp(g_info, next) != 0)
  {
    memcpy(g_info, next, i + 1U);
    g_dirty = true;
  }
}

void Display_SetTask(uint8_t task_id)
{
  if (task_id <= KEY_COUNT && g_task != task_id)
  {
    g_task = task_id;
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
    /* 只有时间变化时，更新第三行第 10～16 列。忙时保留刷新请求。 */
    if (OLED_ShowString(3U, 10U, timer, 2U) == OLED_OK)
    {
      g_last_timer_ms = now;
    }
    return;
  }

  char lines[4][17];
  put_text(lines[0], g_imu == IMU_READY ? "IMU: READY" :
      (g_imu == IMU_ERROR ? "IMU: ERROR" : "IMU: CALIBRATING"));
  put_text(lines[1], "STATE: ");
  memcpy(&lines[1][7], g_state_names[g_state], strlen(g_state_names[g_state]));
  put_text(lines[2], g_info);
  memcpy(&lines[2][9], timer, 7U);
  put_text(lines[3], "TASK: -- KEY:--");
  if (g_task != 0U)
  {
    lines[3][6] = 'T';
    lines[3][7] = (char)('0' + g_task);
  }
  if (g_key != 0U)
  {
    lines[3][13] = 'K';
    lines[3][14] = (char)('0' + g_key);
  }
  /* 驱动同步复制 64 字节文本，返回后栈缓冲可立即复用。 */
  if (OLED_ShowFourLines(lines[0], lines[1], lines[2], lines[3]) == OLED_OK)
  {
    g_dirty = false;
    g_last_timer_ms = now;
  }
}
