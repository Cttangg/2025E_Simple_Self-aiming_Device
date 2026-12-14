#include "questions.h"
#include "questions_config.h"
#include "task_app.h"
#include "display.h"
#include "grayscale.h"
#include "heading_hold.h"
#include "heading_hold_config.h"
#include "imu_attitude.h"
#include "line_track.h"
#include "track_entry.h"
#include "main.h"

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
      if (!LineTrack_TakeOver(QUESTION2_CRUISE_MMPS, heading.base_mmps))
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
  LineTrack_GetStatus(&line);
  if (g_q3_phase == Q3_CB || g_q3_phase == Q3_DA)
  {
    if (line.state != LINE_TRACK_RUNNING) { TaskApp_Fault(); return; }
    if (!Grayscale_IsAllWhite(line.bitmap))
    {
      if (elapsed >= QUESTION3_ARC_TIMEOUT_MS) { TaskApp_Timeout(); }
      return;
    }
    if (g_q3_phase == Q3_DA) { TaskApp_Complete(); return; }
    /* B点直接接BD，保留当前轮速目标、差速和A点参考。 */
    LineTrack_Stop();
    if (!HeadingHold_TakeOver(QUESTION3_CRUISE_MMPS, q3_target(QUESTION3_BD_DEG), line.base_mmps))
    {
      TaskApp_Fault();
      return;
    }
    g_q3_phase = Q3_BD;
    g_q3_phase_ms = now;
    Display_SetPath(DISPLAY_PATH_BD);
    TaskApp_NodeReached();
    return;
  }

  HeadingHold_Status heading;
  HeadingHold_GetStatus(&heading);
  if (heading.state != HEADING_HOLD_RUNNING) { TaskApp_Fault(); return; }
  if (g_q3_phase == Q3_AC || g_q3_phase == Q3_BD)
  {
    if (Grayscale_IsAllWhite(line.bitmap))
    {
      if (elapsed >= QUESTION3_STRAIGHT_TIMEOUT_MS) { TaskApp_Timeout(); }
      return;
    }
    bool at_c = g_q3_phase == Q3_AC;
    if (!HeadingHold_SetAbsoluteTarget(q3_target(at_c ? QUESTION3_C_DEG : QUESTION3_D_DEG)))
    {
      TaskApp_Fault();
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
  if (!TrackEntry_Ready(g_q3_initial_error, heading.error_01deg,
                        QUESTION3_ENTRY_TURN_DEG * 10, line.bitmap)) { return; }
  HeadingHold_Stop();
  if (!LineTrack_TakeOver(QUESTION3_CRUISE_MMPS, heading.base_mmps))
  {
    TaskApp_Fault();
    return;
  }
  g_q3_phase = g_q3_phase == Q3_CORRECT_C ? Q3_CB : Q3_DA;
  g_q3_phase_ms = now;
}

void Question3_Stop(void)
{
  g_q3_phase = Q3_IDLE;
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
