#include "task_app.h"
#include "task_app_config.h"
#include "questions.h"
#include "questions_config.h"
#include "ac_test.h"
#include "chassis.h"
#include "display.h"
#include "heading_hold.h"
#include "imu_attitude.h"
#include "indicator.h"
#include "line_track.h"
#include "main.h"
#include <stddef.h>

/* 数值即提示优先级。 */
enum { SIGNAL_NONE, SIGNAL_SELECT, SIGNAL_NODE, SIGNAL_START,
       SIGNAL_COMPLETE, SIGNAL_CANCEL, SIGNAL_FAULT };
static TaskApp_Status g_status;
static uint8_t g_held, g_signal;
static uint32_t g_state_ms, g_signal_ms;
static uint32_t g_lap_start_ms;

static void question_stop(void)
{
  g_status.elapsed_ms = HAL_GetTick() - g_state_ms;
  switch (g_status.question)
  {
    case 1: Question1_Stop(); break;
    case 2: Question2_Stop(); break;
    case 3: Question3_Stop(); break;
    case 4: Question4_Stop(); break;
    default: break;
  }
}

static void stop_motion(void)
{
  if (g_status.state == TASK_APP_RUNNING) { question_stop(); }
  AcTest_Release();
  LineTrack_Stop();
  HeadingHold_Stop();
  Chassis_Stop();
}

static void signal_clear(void)
{
  g_signal = SIGNAL_NONE;
  LED_Set(false);
  Buzzer_Set(false);
}

static void signal_task(void)
{
  if (g_signal == SIGNAL_NONE) { return; }
  uint32_t elapsed = HAL_GetTick() - g_signal_ms;
  uint32_t duration;
  bool on;
  switch (g_signal)
  {
    case SIGNAL_SELECT: duration = TASK_APP_SELECT_MS; on = true; break;
    case SIGNAL_NODE: duration = TASK_APP_NODE_MS; on = true; break;
    case SIGNAL_COMPLETE: duration = TASK_APP_COMPLETE_MS; on = true; break;
    default:
    {
      uint32_t pulse = g_signal == SIGNAL_CANCEL ? TASK_APP_CANCEL_PULSE_MS :
                       (g_signal == SIGNAL_FAULT ? TASK_APP_FAULT_PULSE_MS : TASK_APP_START_PULSE_MS);
      duration = (g_signal == SIGNAL_FAULT ? 5U : 3U) * pulse;
      on = ((elapsed / pulse) & 1U) == 0U;
      break;
    }
  }
  if (elapsed >= duration) { signal_clear(); return; }
  LED_Set(on);
  Buzzer_Set(on);
}

static void signal_play(uint8_t signal)
{
  if (signal < g_signal) { return; }
  g_signal = signal;
  g_signal_ms = HAL_GetTick();
  signal_task();
}

static void ready(void)
{
  g_status.state = g_status.question == 0U ? TASK_APP_IDLE : TASK_APP_READY;
  Display_SetState(g_status.question == 0U ? DISPLAY_IDLE : DISPLAY_READY);
  Display_SetPath(DISPLAY_PATH_NONE);
}

static bool imu_ready(void)
{
  ImuAttitude_Sample sample;
  return ImuAttitude_GetLatest(&sample) && sample.calibrated && sample.heading_continuous;
}

static void fault(TaskApp_Error error)
{
  g_status.error = (uint8_t)error;
  stop_motion();
  g_status.state = TASK_APP_FAULT;
  Display_SetState(error == TASK_APP_ERROR_TIMEOUT ? DISPLAY_TIMEOUT : DISPLAY_FAULT);
  signal_play(SIGNAL_FAULT);
}

void TaskApp_Init(void)
{
  g_status = (TaskApp_Status){0};
  g_held = Key_GetPressedMask();
  signal_clear();
  Display_SetTask(0U);
  ready();
}

static void begin_start(uint8_t laps)
{
  stop_motion();
  g_status.target_laps = laps;
  g_status.elapsed_ms = 0U;
  g_status.completed_laps = 0U;
  g_status.last_lap_ms = 0U;
  if (!imu_ready()) { fault(TASK_APP_ERROR_IMU); return; }
  g_status.error = TASK_APP_ERROR_NONE;
  g_status.state = TASK_APP_STARTING;
  g_state_ms = HAL_GetTick();
  Display_SetState(DISPLAY_START);
  signal_play(SIGNAL_START);
}

bool TaskApp_StartQ4(int32_t laps)
{
  if (laps < 1 || laps > QUESTION4_MAX_LAPS ||
      (g_status.state != TASK_APP_IDLE && g_status.state != TASK_APP_READY))
  {
    return false;
  }
  g_status.question = 4U;
  Display_SetTask(4U);
  begin_start((uint8_t)laps);
  return g_status.state == TASK_APP_STARTING;
}

bool TaskApp_LapReached(uint32_t now)
{
  g_status.last_lap_ms = now - g_lap_start_ms;
  g_lap_start_ms = now;
  return ++g_status.completed_laps >= g_status.target_laps;
}

void TaskApp_OnKeyEvent(const Key_Event *event)
{
  if (event == NULL || event->key >= KEY_COUNT) { return; }
  uint8_t bit = (uint8_t)(1U << event->key);
  if (event->type == KEY_EVENT_RELEASED) { g_held &= (uint8_t)~bit; return; }
  if (event->type != KEY_EVENT_PRESSED || (g_held & bit) != 0U) { return; }
  g_held |= bit;
  Display_OnKeyPressed((Key_Id)event->key);
  if (g_status.state == TASK_APP_STARTING || g_status.state == TASK_APP_RUNNING)
  {
    stop_motion();
    g_status.state = TASK_APP_CANCELLING;
    g_state_ms = HAL_GetTick();
    Display_SetState(DISPLAY_CANCEL);
    signal_play(SIGNAL_CANCEL);
    return;
  }
  if (g_status.state == TASK_APP_COMPLETING || g_status.state == TASK_APP_CANCELLING) { return; }
  uint8_t question = (uint8_t)(event->key + 1U);
  if (g_status.state != TASK_APP_READY || question != g_status.question)
  {
    stop_motion();
    signal_clear();
    g_status.question = question;
    g_status.elapsed_ms = 0U;
    g_status.target_laps = g_status.completed_laps = 0U;
    g_status.last_lap_ms = 0U;
    g_status.error = TASK_APP_ERROR_NONE;
    Display_SetTask(question);
    ready();
    signal_play(SIGNAL_SELECT);
    return;
  }
  begin_start(question == 4U ? QUESTION4_DEFAULT_LAPS : 1U);
}

void TaskApp_Task(void)
{
  signal_task();
  uint32_t elapsed = HAL_GetTick() - g_state_ms;
  if (g_status.state == TASK_APP_STARTING && elapsed >= TASK_APP_START_MS)
  {
    if (!imu_ready()) { fault(TASK_APP_ERROR_IMU); return; }
    bool accepted = false;
    g_status.state = TASK_APP_RUNNING;
    Display_SetState(DISPLAY_RUN);
    g_state_ms = g_lap_start_ms = HAL_GetTick();
    switch (g_status.question)
    {
      case 1: accepted = Question1_Start(); break;
      case 2: accepted = Question2_Start(); break;
      case 3: accepted = Question3_Start(); break;
      case 4: accepted = Question4_Start(); break;
      default: break;
    }
    if (!accepted) { fault(TASK_APP_ERROR_START_REJECTED); }
    return;
  }
  if ((g_status.state == TASK_APP_COMPLETING && elapsed >= TASK_APP_COMPLETE_MS) ||
      (g_status.state == TASK_APP_CANCELLING && elapsed >= 3U * TASK_APP_CANCEL_PULSE_MS))
  {
    ready();
  }
  if (g_status.state != TASK_APP_RUNNING) { return; }
  switch (g_status.question)
  {
    case 1: Question1_Task(); break;
    case 2: Question2_Task(); break;
    case 3: Question3_Task(); break;
    case 4: Question4_Task(); break;
    default: break;
  }
}

void TaskApp_NodeReached(void)
{
  if (g_status.state == TASK_APP_RUNNING) { signal_play(SIGNAL_NODE); }
}

void TaskApp_Complete(void)
{
  if (g_status.state != TASK_APP_RUNNING) { return; }
  stop_motion();
  g_status.state = TASK_APP_COMPLETING;
  g_state_ms = HAL_GetTick();
  Display_SetState(DISPLAY_DONE);
  signal_play(SIGNAL_COMPLETE);
}

void TaskApp_Fault(void)
{
  fault(TASK_APP_ERROR_ROUTE);
}

void TaskApp_Timeout(void)
{
  fault(TASK_APP_ERROR_TIMEOUT);
}

void TaskApp_Release(void)
{
  if (g_status.state == TASK_APP_RUNNING) { question_stop(); }
  signal_clear();
  ready();
}

void TaskApp_ManualIndicators(void)
{
  if (g_signal != SIGNAL_NONE) { signal_clear(); }
  if (g_status.state == TASK_APP_STARTING || g_status.state == TASK_APP_COMPLETING ||
      g_status.state == TASK_APP_CANCELLING) { ready(); }
}

void TaskApp_GetStatus(TaskApp_Status *out)
{
  if (out == NULL) { return; }
  *out = g_status;
  if (g_status.state == TASK_APP_RUNNING) { out->elapsed_ms = HAL_GetTick() - g_state_ms; }
}
