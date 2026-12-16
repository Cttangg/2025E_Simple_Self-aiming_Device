#include "task_app.h"
#include "task_app_config.h"
#include "chassis.h"
#include "display.h"
#include "heading_hold.h"
#include "imu_attitude.h"
#include "indicator.h"
#include "line_track.h"
#include "main.h"
#include <stddef.h>

/* 数值即提示优先级。 */
enum
{
  SIGNAL_NONE,
  SIGNAL_SELECT,
  SIGNAL_NODE,
  SIGNAL_START,
  SIGNAL_COMPLETE,
  SIGNAL_CANCEL,
  SIGNAL_FAULT
};

static TaskApp_Status g_status;
static TaskApp_Hooks g_hooks[KEY_COUNT];
static uint8_t g_held, g_signal;
static uint32_t g_state_ms, g_signal_ms;

static void active_task_stop(void)
{
  g_status.elapsed_ms = HAL_GetTick() - g_state_ms;
  if (g_status.task_id >= 1U && g_status.task_id <= KEY_COUNT)
  {
    void (*stop_fn)(void) = g_hooks[g_status.task_id - 1U].stop;
    if (stop_fn != NULL)
    {
      stop_fn();
    }
  }
}

static void stop_motion(void)
{
  if (g_status.state == TASK_APP_RUNNING)
  {
    active_task_stop();
  }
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
  if (g_signal == SIGNAL_NONE)
  {
    return;
  }
  uint32_t elapsed = HAL_GetTick() - g_signal_ms;
  uint32_t duration;
  bool on;
  switch (g_signal)
  {
    case SIGNAL_SELECT:
      duration = TASK_APP_SELECT_MS;
      on = true;
      break;
    case SIGNAL_NODE:
      duration = TASK_APP_NODE_MS;
      on = true;
      break;
    case SIGNAL_COMPLETE:
      duration = TASK_APP_COMPLETE_MS;
      on = true;
      break;
    default:
    {
      uint32_t pulse = g_signal == SIGNAL_CANCEL ? TASK_APP_CANCEL_PULSE_MS :
                       (g_signal == SIGNAL_FAULT ? TASK_APP_FAULT_PULSE_MS : TASK_APP_START_PULSE_MS);
      duration = (g_signal == SIGNAL_FAULT ? 5U : 3U) * pulse;
      on = ((elapsed / pulse) & 1U) == 0U;
      break;
    }
  }
  if (elapsed >= duration)
  {
    signal_clear();
    return;
  }
  LED_Set(on);
  Buzzer_Set(on);
}

static void signal_play(uint8_t signal)
{
  if (signal < g_signal)
  {
    return;
  }
  g_signal = signal;
  g_signal_ms = HAL_GetTick();
  signal_task();
}

static void ready(void)
{
  g_status.state = g_status.task_id == 0U ? TASK_APP_IDLE : TASK_APP_READY;
  Display_SetState(g_status.task_id == 0U ? DISPLAY_IDLE : DISPLAY_READY);
  Display_SetInfo(NULL);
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

bool TaskApp_Register(uint8_t task_id, const TaskApp_Hooks *hooks)
{
  if (task_id < 1U || task_id > KEY_COUNT)
  {
    return false;
  }
  if (hooks == NULL)
  {
    g_hooks[task_id - 1U] = (TaskApp_Hooks){0};
  }
  else
  {
    g_hooks[task_id - 1U] = *hooks;
  }
  return true;
}

static void begin_start(void)
{
  stop_motion();
  g_status.elapsed_ms = 0U;
  if (!imu_ready())
  {
    fault(TASK_APP_ERROR_IMU);
    return;
  }
  g_status.error = TASK_APP_ERROR_NONE;
  g_status.state = TASK_APP_STARTING;
  g_state_ms = HAL_GetTick();
  Display_SetState(DISPLAY_START);
  signal_play(SIGNAL_START);
}

void TaskApp_OnKeyEvent(const Key_Event *event)
{
  if (event == NULL || event->key >= KEY_COUNT)
  {
    return;
  }
  uint8_t bit = (uint8_t)(1U << event->key);
  if (event->type == KEY_EVENT_RELEASED)
  {
    g_held &= (uint8_t)~bit;
    return;
  }
  if (event->type != KEY_EVENT_PRESSED || (g_held & bit) != 0U)
  {
    return;
  }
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
  if (g_status.state == TASK_APP_COMPLETING || g_status.state == TASK_APP_CANCELLING)
  {
    return;
  }
  uint8_t task_id = (uint8_t)(event->key + 1U);
  if (g_status.state != TASK_APP_READY || task_id != g_status.task_id)
  {
    stop_motion();
    signal_clear();
    g_status.task_id = task_id;
    g_status.elapsed_ms = 0U;
    g_status.error = TASK_APP_ERROR_NONE;
    Display_SetTask(task_id);
    ready();
    signal_play(SIGNAL_SELECT);
    return;
  }
  begin_start();
}

void TaskApp_Task(void)
{
  signal_task();
  uint32_t elapsed = HAL_GetTick() - g_state_ms;
  if (g_status.state == TASK_APP_STARTING && elapsed >= TASK_APP_START_MS)
  {
    if (!imu_ready())
    {
      fault(TASK_APP_ERROR_IMU);
      return;
    }
    bool accepted = false;
    g_status.state = TASK_APP_RUNNING;
    Display_SetState(DISPLAY_RUN);
    g_state_ms = HAL_GetTick();
    if (g_status.task_id >= 1U && g_status.task_id <= KEY_COUNT)
    {
      bool (*start_fn)(void) = g_hooks[g_status.task_id - 1U].start;
      if (start_fn != NULL)
      {
        accepted = start_fn();
      }
    }
    if (!accepted)
    {
      fault(TASK_APP_ERROR_START_REJECTED);
    }
    return;
  }
  if ((g_status.state == TASK_APP_COMPLETING && elapsed >= TASK_APP_COMPLETE_MS) ||
      (g_status.state == TASK_APP_CANCELLING && elapsed >= 3U * TASK_APP_CANCEL_PULSE_MS))
  {
    ready();
  }
  if (g_status.state != TASK_APP_RUNNING)
  {
    return;
  }
  if (g_status.task_id >= 1U && g_status.task_id <= KEY_COUNT)
  {
    void (*task_fn)(void) = g_hooks[g_status.task_id - 1U].task;
    if (task_fn != NULL)
    {
      task_fn();
    }
  }
}

void TaskApp_NodeReached(void)
{
  if (g_status.state == TASK_APP_RUNNING)
  {
    signal_play(SIGNAL_NODE);
  }
}

void TaskApp_Complete(void)
{
  if (g_status.state != TASK_APP_RUNNING)
  {
    return;
  }
  stop_motion();
  g_status.state = TASK_APP_COMPLETING;
  g_state_ms = HAL_GetTick();
  Display_SetState(DISPLAY_DONE);
  signal_play(SIGNAL_COMPLETE);
}

void TaskApp_Fault(void)
{
  fault(TASK_APP_ERROR_FAULT);
}

void TaskApp_Timeout(void)
{
  fault(TASK_APP_ERROR_TIMEOUT);
}

void TaskApp_Release(void)
{
  if (g_status.state == TASK_APP_RUNNING)
  {
    active_task_stop();
  }
  signal_clear();
  ready();
}

void TaskApp_ManualIndicators(void)
{
  if (g_signal != SIGNAL_NONE)
  {
    signal_clear();
  }
  if (g_status.state == TASK_APP_STARTING || g_status.state == TASK_APP_COMPLETING ||
      g_status.state == TASK_APP_CANCELLING)
  {
    ready();
  }
}

void TaskApp_GetStatus(TaskApp_Status *out)
{
  if (out == NULL)
  {
    return;
  }
  *out = g_status;
  if (g_status.state == TASK_APP_RUNNING)
  {
    out->elapsed_ms = HAL_GetTick() - g_state_ms;
  }
}
