#include "display.h"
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
  if (!g_dirty || OLED_IsBusy())
  {
    return;
  }

  char lines[4][17];
  put_text(lines[0], g_imu == IMU_READY ? "IMU: READY" :
      (g_imu == IMU_ERROR ? "IMU: ERROR" : "IMU: CALIBRATING"));
  put_text(lines[1], "STATE: ");
  memcpy(&lines[1][7], g_state_names[g_state], strlen(g_state_names[g_state]));
  put_text(lines[2], "PATH: ");
  memcpy(&lines[2][6], g_path_names[g_path], 2U);
  put_text(lines[3], "TASK: -- KEY:--");
  if (g_task != 0U)
  {
    lines[3][6] = 'H';
    lines[3][7] = (char)('0' + g_task);
  }
  if (g_key != 0U)
  {
    lines[3][13] = 'K';
    lines[3][14] = (char)('0' + g_key);
  }
  /* 驱动同步复制64字节文本，返回后栈缓冲可立即复用。 */
  if (OLED_ShowFourLines(lines[0], lines[1], lines[2], lines[3]) == OLED_OK)
  {
    g_dirty = false;
  }
}
