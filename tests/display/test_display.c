#include "display.h"
#include "task_app.h"
#include "oled.h"
#include "icm45686.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t now;
static bool initialized, calibrated, ready, busy;
static OLED_Result submit_result;
static unsigned submits;
static unsigned partial;
static TaskApp_Status task;
static char screen[4][17];

uint32_t HAL_GetTick(void) { return now; }
void TaskApp_GetStatus(TaskApp_Status *out) { *out = task; }
OLED_Result OLED_ShowString(uint8_t line, uint8_t column, const char *text, uint8_t size)
{
  assert(line == 3U && column == 10U && size == 2U && strlen(text) == 7U);
  ++partial;
  if (submit_result == OLED_OK) { memcpy(&screen[2][9], text, 7U); }
  return submit_result;
}
bool ImuAttitude_IsCalibrated(void) { return calibrated; }
void Icm45686_GetStatus(Icm45686_Status *out)
{
  memset(out, 0, sizeof(*out));
  out->initialized = initialized;
}
bool OLED_IsReady(void) { return ready; }
bool OLED_IsBusy(void) { return busy; }
OLED_Result OLED_ShowFourLines(const char *a, const char *b, const char *c, const char *d)
{
  const char *rows[] = {a, b, c, d};
  ++submits;
  for (unsigned i = 0U; i < 4U; ++i)
  {
    assert(strlen(rows[i]) == 16U);
    memcpy(screen[i], rows[i], 17U);
  }
  return submit_result;
}

static void expect_line(unsigned row, const char *text)
{
  char padded[17];
  memset(padded, ' ', 16U);
  memcpy(padded, text, strlen(text));
  padded[16] = '\0';
  assert(strcmp(screen[row], padded) == 0);
}

int main(void)
{
  initialized = true;
  submit_result = OLED_OK;
  Display_Init();
  Display_Task();
  assert(submits == 0U); /* OLED异步初始化尚未完成。 */
  ready = true;
  Display_Task();
  assert(submits == 1U);
  expect_line(0, "IMU: CALIBRATING");
  expect_line(1, "STATE: IDLE");
  expect_line(2, "PATH: --   0.00s");
  expect_line(3, "TASK: -- KEY:--");

  busy = true;
  calibrated = true;
  now = 100U;
  Display_SetState(DISPLAY_RUN);
  Display_SetPath(DISPLAY_PATH_AC);
  Display_OnKeyPressed(KEY_ID_1);
  Display_SetTask(1U);
  Display_Task();
  Display_OnKeyPressed(KEY_ID_3);
  Display_SetTask(3U);
  Display_Task();
  assert(submits == 1U); /* 忙时保留最新状态，不覆盖发送中的画面。 */
  busy = false;
  Display_Task();
  assert(submits == 2U);
  expect_line(0, "IMU: READY");
  expect_line(1, "STATE: RUN");
  expect_line(2, "PATH: AC   0.00s");
  expect_line(3, "TASK: H3 KEY:K3");
  for (unsigned i = 0U; i < 10U; ++i)
  {
    now += 100U;
    task.elapsed_ms += 100U;
    Display_Task();
  }
  assert(submits == 2U && partial == 10U);
  expect_line(2, "PATH: AC   1.00s");
  task.elapsed_ms = 0U;

  Display_SetState(DISPLAY_IDLE);
  Display_SetPath(DISPLAY_PATH_NONE);
  Display_Task();
  expect_line(1, "STATE: IDLE");
  expect_line(2, "PATH: --   0.00s");
  unsigned previous = submits;
  Display_SetState((Display_State)-1);
  Display_SetPath((Display_Path)99);
  Display_OnKeyPressed((Key_Id)99);
  Display_Task();
  assert(submits == previous);

  submit_result = OLED_ERR_BUSY;
  Display_OnKeyPressed(KEY_ID_4);
  Display_SetTask(4U);
  Display_Task();
  assert(submits == previous + 1U);
  submit_result = OLED_OK;
  Display_Task();
  assert(submits == previous + 2U); /* 请求未被接受则不能清除刷新标志。 */
  expect_line(3, "TASK: H4 KEY:K4");
  Display_OnKeyPressed(KEY_ID_2);
  Display_Task();
  expect_line(3, "TASK: H4 KEY:K2"); /* 取消按键不改变所选题号。 */

  ready = false;
  Display_Task();
  previous = submits;
  ready = true;
  Display_Task();
  assert(submits == previous + 1U); /* OLED重新初始化后恢复状态页。 */
  now += 100U;
  initialized = false;
  Display_Task();
  expect_line(0, "IMU: ERROR");
  now += 100U;
  initialized = true;
  calibrated = false;
  Display_Task();
  expect_line(0, "IMU: CALIBRATING");
  now = UINT32_MAX - 50U;
  Display_Task();
  now += 100U;
  calibrated = true;
  Display_Task();
  expect_line(0, "IMU: READY");
  Display_SetState(DISPLAY_TIMEOUT);
  Display_Task();
  expect_line(1, "STATE: TIMEOUT");
  task.target_laps = 4U;
  Display_SetState(DISPLAY_START);
  Display_Task();
  expect_line(3, "TASK: H4 LAP:0/4");
  Display_SetState(DISPLAY_RUN);
  Display_SetPath(DISPLAY_PATH_AC);
  Display_Task();
  expect_line(3, "TASK: H4 LAP:1/4");
  busy = true;
  now += 100U;
  Display_Task();
  assert(partial == 10U);
  busy = false;
  submit_result = OLED_ERR_BUSY;
  Display_Task();
  submit_result = OLED_OK;
  task.elapsed_ms = 12359U;
  Display_Task();
  assert(partial == 12U);
  expect_line(2, "PATH: AC  12.35s");
  task.completed_laps = 2U;
  Display_SetPath(DISPLAY_PATH_CB);
  Display_Task();
  expect_line(3, "TASK: H4 LAP:3/4");
  task.completed_laps = 4U;
  task.elapsed_ms = 35820U;
  Display_SetState(DISPLAY_DONE);
  Display_SetPath(DISPLAY_PATH_DA);
  Display_Task();
  expect_line(2, "PATH: DA  35.82s");
  expect_line(3, "TASK: H4 LAP:4/4");
  now += 1000U;
  Display_SetState(DISPLAY_READY);
  Display_SetPath(DISPLAY_PATH_NONE);
  Display_Task();
  expect_line(2, "PATH: --  35.82s");
  assert(partial == 12U);
  puts("Display state, deferred refresh and key selection tests passed");
  return 0;
}
