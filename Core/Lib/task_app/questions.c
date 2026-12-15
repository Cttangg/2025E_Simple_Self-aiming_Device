#include "questions.h"
#include "questions_config.h"
#include "task_app.h"
#include "display.h"
#include "grayscale.h"
#include "heading_hold.h"
#include "heading_hold_config.h"
#include "imu_attitude.h"
#include "line_track.h"
#include "motor.h"
#include "chassis_config.h"
#include "track_entry.h"
#include "main.h"
#include <stddef.h>

static uint32_t g_q1_start_ms;
enum { Q2_IDLE, Q2_AB, Q2_BC, Q2_CD, Q2_DA };
static uint8_t g_q2_phase;
static uint32_t g_q2_phase_ms;
static int32_t g_q2_start_yaw_mdeg;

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
  ImuAttitude_Sample sample;
  LineTrack_Status line;
  LineTrack_GetStatus(&line);
  if (!Grayscale_IsAllWhite(Grayscale_Read()) || !Grayscale_IsAllWhite(line.bitmap) ||
      !ImuAttitude_GetLatest(&sample) || !sample.calibrated || !sample.heading_continuous)
  {
    return false;
  }
  g_q2_start_yaw_mdeg = (int32_t)(sample.yaw_deg * 1000.0f) * HEADING_YAW_SIGN;
  if (!HeadingHold_Start(QUESTION2_CRUISE_MMPS, 0)) { return false; }
  LineTrack_Stop();
  g_q2_phase = Q2_AB;
  g_q2_phase_ms = HAL_GetTick();
  Display_SetPath(DISPLAY_PATH_AB);
  return true;
}

void Question2_Task(void)
{
  if (g_q2_phase == Q2_IDLE) { return; }
  LineTrack_Status line;
  LineTrack_GetStatus(&line);
  uint32_t now = HAL_GetTick();
  if (g_q2_phase == Q2_AB || g_q2_phase == Q2_CD)
  {
    HeadingHold_Status heading;
    HeadingHold_GetStatus(&heading);
    if (heading.state != HEADING_HOLD_RUNNING) { TaskApp_Fault(); return; }
    if (!Grayscale_IsAllWhite(line.bitmap))
    {
      HeadingHold_Stop();
      if (!LineTrack_TakeOver(QUESTION2_CRUISE_MMPS, heading.base_mmps, LINE_ENTRY_FREE))
      {
        TaskApp_Fault();
        return;
      }
      g_q2_phase = g_q2_phase == Q2_AB ? Q2_BC : Q2_DA;
      g_q2_phase_ms = now;
      Display_SetPath(g_q2_phase == Q2_BC ? DISPLAY_PATH_BC : DISPLAY_PATH_DA);
      TaskApp_NodeReached();
    }
    else if ((uint32_t)(now - g_q2_phase_ms) >= QUESTION2_STRAIGHT_TIMEOUT_MS)
    {
      TaskApp_Timeout();
    }
    return;
  }
  if (line.state != LINE_TRACK_RUNNING) { TaskApp_Fault(); return; }
  if (Grayscale_IsAllWhite(line.bitmap))
  {
    if (g_q2_phase == Q2_DA) { TaskApp_Complete(); return; }
    /* BC首次全白作为C候选；CD始终对准起跑方向-180度，不把出弧姿态当作零点。 */
    int32_t target = g_q2_start_yaw_mdeg - 180000;
    if (target < -180000) { target += 360000; }
    LineTrack_Stop();
    if (!HeadingHold_TakeOver(QUESTION2_CRUISE_MMPS, target, line.base_mmps))
    {
      TaskApp_Fault();
      return;
    }
    g_q2_phase = Q2_CD;
    g_q2_phase_ms = now;
    Display_SetPath(DISPLAY_PATH_CD);
    TaskApp_NodeReached();
  }
  else if ((uint32_t)(now - g_q2_phase_ms) >= QUESTION2_ARC_TIMEOUT_MS)
  {
    TaskApp_Timeout();
  }
}

void Question2_Stop(void)
{
  g_q2_phase = Q2_IDLE;
}

enum { Q3_IDLE, Q3_AC, Q3_CORRECT_C, Q3_CB, Q3_BD, Q3_CORRECT_D, Q3_DA };
static uint8_t g_q3_phase;
static uint32_t g_q3_phase_ms;
static int32_t g_q3_origin_mdeg;
static int16_t g_q3_initial_error;
static RouteEvent g_events[6U * QUESTION4_MAX_LAPS];
static uint8_t g_event_count, g_last_black;
enum { TRACE_MS = 300, TRACE_STEP = 5, TRACE_SIZE = TRACE_MS / TRACE_STEP + 1 };
static TrackTrace g_trace[2U * QUESTION4_MAX_LAPS][TRACE_SIZE];
static uint8_t g_trace_count[2U * QUESTION4_MAX_LAPS], g_windows;
static uint16_t g_next_ms;

const RouteEvent *Question_LogAt(uint8_t index)
{
  return g_q3_phase == Q3_IDLE && index < g_event_count ? &g_events[index] : NULL;
}

static void record_attitude(int16_t *angle, int16_t *speed)
{
  ImuAttitude_Sample s;
  *angle = *speed = 9999;
  if (ImuAttitude_GetLatest(&s) && s.calibrated && s.heading_continuous)
  {
    int32_t yaw = (int32_t)(s.yaw_deg * 1000.0f) * HEADING_YAW_SIGN - g_q3_origin_mdeg;
    if (yaw >= 180000) { yaw -= 360000; }
    else if (yaw < -180000) { yaw += 360000; }
    *angle = (int16_t)(yaw / 100);
    float rate = s.yaw_rate_valid ? s.yaw_rate_dps : s.gyro_dps[2];
    *speed = (int16_t)(rate * 10.0f * HEADING_YAW_SIGN);
  }
}

static int16_t wheel_mmps(Motor_Id id)
{
  Motor_SpeedSample s;
  if (Motor_GetSpeedSample(id, &s) != MOTOR_OK ||
      s.speed_milli > 1000000 || s.speed_milli < -1000000) { return INT16_MIN; }
  return (int16_t)(s.speed_milli * 100 / CHASSIS_MILLI_PER_MMPS_X100);
}

static void trace_sample(uint32_t elapsed, const LineTrack_Status *line)
{
  if (elapsed > TRACE_MS || !g_windows) { return; }
  uint8_t w = g_windows - 1U;
  uint8_t n = g_trace_count[w];
  if (n >= TRACE_SIZE || (n && g_trace[w][n - 1U].elapsed_ms == elapsed)) { return; }
  TrackTrace *t = &g_trace[w][n];
  t->elapsed_ms = (uint16_t)elapsed;
  t->bitmap = line->bitmap;
  t->error_mm = (int8_t)(line->error_01mm / 10);
  t->dv_mmps = line->dv_mmps;
  t->base_mmps = line->base_mmps;
  t->left_mmps = wheel_mmps(MOTOR_1);
  t->right_mmps = wheel_mmps(MOTOR_2);
  record_attitude(&t->yaw_01deg, &t->rate_01dps);
  g_trace_count[w] = n + 1U;
  g_next_ms = (uint16_t)((elapsed / TRACE_STEP + 1U) * TRACE_STEP);
}

/* 在循迹外环之后记录实际板上时间，前台延迟时不补造采样。 */
void Question_TraceTask(void)
{
  if (g_q3_phase != Q3_CB && g_q3_phase != Q3_DA) { return; }
  uint32_t elapsed = HAL_GetTick() - g_q3_phase_ms;
  if (elapsed < g_next_ms || elapsed > TRACE_MS) { return; }
  LineTrack_Status line;
  LineTrack_GetStatus(&line);
  trace_sample(elapsed, &line);
}

const TrackTrace *Question_TraceAt(uint8_t window, uint8_t index)
{
  return g_q3_phase == Q3_IDLE && window < g_windows && index < g_trace_count[window]
      ? &g_trace[window][index] : NULL;
}

/* 在切换前保存原控制器的输出。中途接管失败时将本条标为故障。 */
static void record_exit(uint32_t now, const LineTrack_Status *line,
                        const HeadingHold_Status *heading, uint8_t reason)
{
  if (g_event_count >= sizeof(g_events) / sizeof(g_events[0])) { return; }
  RouteEvent *e = &g_events[g_event_count++];
  e->board_ms = now;
  e->duration_ms = (uint16_t)(now - g_q3_phase_ms);
  e->phase = g_q3_phase;
  e->reason = reason;
  e->bitmap = line->bitmap;
  e->last_black = g_last_black;
  e->dv_mmps = heading ? heading->dv_mmps : line->dv_mmps;
  e->base_mmps = heading ? heading->base_mmps : line->base_mmps;
  e->error_01deg = heading ? heading->error_01deg : 9999;
  record_attitude(&e->yaw_01deg, &e->rate_01dps);
  if (!heading) { trace_sample(now - g_q3_phase_ms, line); }
  g_last_black = 0U;
}

static void handoff_failed(void)
{
  g_events[g_event_count - 1U].reason = ROUTE_FAULT;
  g_q3_phase = Q3_IDLE;
  TaskApp_Fault();
}

static int32_t q3_target(int32_t deg)
{
  int32_t target = g_q3_origin_mdeg + deg * 1000;
  if (target >= 180000) { target -= 360000; }
  else if (target < -180000) { target += 360000; }
  return target;
}

bool Question3_Start(void)
{
  ImuAttitude_Sample sample;
  LineTrack_Status line;
  LineTrack_GetStatus(&line);
  if (!Grayscale_IsAllWhite(Grayscale_Read()) || !Grayscale_IsAllWhite(line.bitmap) ||
      !ImuAttitude_GetLatest(&sample) || !sample.calibrated || !sample.heading_continuous ||
      !HeadingHold_Start(QUESTION3_CRUISE_MMPS, QUESTION3_AC_DEG))
  {
    return false;
  }
  g_q3_origin_mdeg = (int32_t)(sample.yaw_deg * 1000.0f) * HEADING_YAW_SIGN;
  g_q3_phase = Q3_AC;
  g_event_count = g_last_black = 0U;
  g_windows = 0U;
  LineTrack_ResetLog();
  g_q3_phase_ms = HAL_GetTick();
  Display_SetPath(DISPLAY_PATH_AC);
  return true;
}

void Question3_Task(void)
{
  if (g_q3_phase == Q3_IDLE) { return; }
  uint32_t now = HAL_GetTick();
  uint32_t elapsed = now - g_q3_phase_ms;
  LineTrack_Status line;
  bool arc = g_q3_phase == Q3_CB || g_q3_phase == Q3_DA;
  if (arc) { LineTrack_GetArcStatus(&line); }
  else { LineTrack_GetStatus(&line); }
  if (line.bitmap) { g_last_black = line.bitmap; }
  if (arc)
  {
    if (line.state != LINE_TRACK_RUNNING) { TaskApp_Fault(); return; }
    if (!Grayscale_IsAllWhite(line.bitmap))
    {
      if (elapsed >= QUESTION3_ARC_TIMEOUT_MS) { TaskApp_Timeout(); }
      return;
    }
    bool at_a = g_q3_phase == Q3_DA;
    bool done = at_a && TaskApp_LapReached(now);
    record_exit(now, &line, NULL, done ? ROUTE_DONE : ROUTE_NEXT);
    if (done)
    {
      g_q3_phase = Q3_IDLE;
      TaskApp_Complete();
      return;
    }
    /* A点跨圈接AC，B点接BD。始终沿用第一次起跑的航向参考。 */
    LineTrack_Stop();
    int32_t target = q3_target(at_a ? QUESTION4_AC_DEG : QUESTION3_BD_DEG);
    if (!HeadingHold_TakeOver(QUESTION3_CRUISE_MMPS, target, line.base_mmps))
    {
      handoff_failed();
      return;
    }
    g_q3_phase = at_a ? Q3_AC : Q3_BD;
    g_q3_phase_ms = now;
    Display_SetPath(at_a ? DISPLAY_PATH_AC : DISPLAY_PATH_BD);
    TaskApp_NodeReached();
    return;
  }

  HeadingHold_Status heading;
  HeadingHold_GetStatus(&heading);
  if (heading.state != HEADING_HOLD_RUNNING) { TaskApp_Fault(); return; }
  if (g_q3_phase == Q3_AC || g_q3_phase == Q3_BD)
  {
    if (elapsed < QUESTION3_CAPTURE_GUARD_MS) { return; }
    if (Grayscale_IsAllWhite(line.bitmap))
    {
      if (elapsed >= QUESTION3_STRAIGHT_TIMEOUT_MS) { TaskApp_Timeout(); }
      return;
    }
    bool at_c = g_q3_phase == Q3_AC;
    record_exit(now, &line, &heading, ROUTE_NEXT);
    if (!HeadingHold_SetTightAbsoluteTarget(q3_target(at_c ? QUESTION3_C_DEG : QUESTION3_D_DEG)))
    {
      handoff_failed();
      return;
    }
    HeadingHold_GetStatus(&heading);
    g_q3_initial_error = heading.error_01deg;
    g_q3_phase = at_c ? Q3_CORRECT_C : Q3_CORRECT_D;
    g_q3_phase_ms = now;
    Display_SetPath(at_c ? DISPLAY_PATH_CB : DISPLAY_PATH_DA);
    TaskApp_NodeReached();
    return;
  }
  if (elapsed >= QUESTION3_CORRECTION_TIMEOUT_MS) { TaskApp_Timeout(); return; }
  bool left = g_q3_phase == Q3_CORRECT_C;
  if (!TrackEntry_Ready(g_q3_initial_error, heading.error_01deg,
                        QUESTION3_ENTRY_TURN_DEG * 10, line.bitmap,
                        left ? TRACK_ENTRY_C_MASK : TRACK_ENTRY_D_MASK)) { return; }
  record_exit(now, &line, &heading, ROUTE_NEXT);
  HeadingHold_Stop();
  LineTrack_Entry entry = left ? LINE_ENTRY_LEFT : LINE_ENTRY_RIGHT;
  if (!LineTrack_TakeOver(QUESTION3_CRUISE_MMPS, heading.base_mmps, entry))
  {
    handoff_failed();
    return;
  }
  g_q3_phase = left ? Q3_CB : Q3_DA;
  g_q3_phase_ms = now;
  g_trace_count[g_windows++] = 0U;
  LineTrack_GetStatus(&line);
  trace_sample(0U, &line);
}

void Question3_Stop(void)
{
  if (g_q3_phase == Q3_IDLE) { return; }
  TaskApp_Status task;
  LineTrack_Status line;
  HeadingHold_Status heading;
  TaskApp_GetStatus(&task);
  LineTrack_GetStatus(&line);
  bool tracking = g_q3_phase == Q3_CB || g_q3_phase == Q3_DA;
  if (!tracking) { HeadingHold_GetStatus(&heading); }
  uint8_t reason = task.error == TASK_APP_ERROR_TIMEOUT ? ROUTE_TIMEOUT :
      (task.error == TASK_APP_ERROR_NONE ? ROUTE_CANCEL : ROUTE_FAULT);
  record_exit(HAL_GetTick(), &line, tracking ? NULL : &heading, reason);
  g_q3_phase = Q3_IDLE;
}

bool Question4_Start(void)
{
  return Question3_Start();
}

void Question4_Task(void)
{
  Question3_Task();
}

void Question4_Stop(void)
{
  Question3_Stop();
}
