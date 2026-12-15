#include "ac_test.h"
#include "ac_test_config.h"
#include "q2_probe_config.h"
#include "bd_test_config.h"
#include "track_entry.h"
#include "chassis.h"
#include "grayscale.h"
#include "line_track.h"
#include "main.h"
#include "imu_attitude.h"
#include "heading_hold_config.h"
#include <stddef.h>

static AcTest_Status g_status;
static uint32_t g_start_ms;
static uint32_t g_correction_start_ms;
static int16_t g_correction_rel_deg, g_cruise_mmps;
static int16_t g_entry_turn_01deg = AC_TEST_ENTRY_TURN_DEG * 10;
static int16_t g_correction_initial_error;
static bool g_correct_after_line;
static bool g_q2_probe;
static int32_t g_probe_prev_yaw_mdeg, g_probe_yaw_mdeg;
static bool g_arc_start, g_ac2;
static int16_t g_arc_rel_deg;
static int32_t g_arc_origin_mdeg;
static uint32_t g_arc_phase_ms;

static int32_t wrap_mdeg(int32_t angle)
{
  angle %= 360000;
  return angle >= 180000 ? angle - 360000 : (angle < -180000 ? angle + 360000 : angle);
}

static bool read_probe_attitude(int32_t *yaw, int16_t *rate)
{
  ImuAttitude_Sample sample;
  if (!ImuAttitude_GetLatest(&sample) || !sample.calibrated || !sample.heading_continuous)
  {
    return false;
  }
  *yaw = (int32_t)(sample.yaw_deg * 1000.0f) * HEADING_YAW_SIGN;
  float dps = sample.yaw_rate_valid ? sample.yaw_rate_dps : sample.gyro_dps[2];
  *rate = (int16_t)(dps * 10.0f * HEADING_YAW_SIGN);
  return true;
}

static bool active(void)
{
  return g_status.state == AC_TEST_RUNNING || g_status.state == AC_TEST_CORRECTING ||
         g_status.state == AC_TEST_TRACKING || g_status.state == AC_TEST_CB_APPROACH ||
         g_status.state == AC_TEST_CB_TRACKING;
}

static void finish(AcTest_State state)
{
  HeadingHold_Stop();
  LineTrack_Stop();
  Chassis_Stop();
  g_status.state = (uint8_t)state;
}

static bool start(int32_t cruise_mmps, int32_t rel_deg, bool correct, int32_t correction_rel_deg)
{
  LineTrack_Status line;
  LineTrack_GetStatus(&line);
  if (active() || correction_rel_deg < -180 || correction_rel_deg > 180 ||
      !Grayscale_IsAllWhite(line.bitmap) ||
      !Grayscale_IsAllWhite(Grayscale_Read()))
  {
    return false;
  }
  if (!HeadingHold_Start(cruise_mmps, rel_deg))
  {
    return false;
  }
  LineTrack_Stop();
  g_start_ms = HAL_GetTick();
  g_status = (AcTest_Status){0};
  g_q2_probe = false;
  g_arc_start = false;
  g_ac2 = false;
  g_correct_after_line = correct;
  g_correction_rel_deg = (int16_t)correction_rel_deg;
  g_cruise_mmps = (int16_t)cruise_mmps;
  g_status.bitmap = 0U;
  HeadingHold_GetStatus(&g_status.heading);
  g_status.state = AC_TEST_RUNNING;
  return true;
}

bool AcTest_Start(int32_t cruise_mmps, int32_t rel_deg)
{
  return start(cruise_mmps, rel_deg, false, 0);
}

bool AcTest_StartWithCorrection(int32_t cruise_mmps, int32_t rel_deg, int32_t correction_rel_deg)
{
  return start(cruise_mmps, rel_deg, true, correction_rel_deg);
}

bool AcTest_StartQ2Probe(int32_t cruise_mmps)
{
  int32_t yaw;
  int16_t rate;
  if (!read_probe_attitude(&yaw, &rate) || !start(cruise_mmps, 0, false, 0))
  {
    return false;
  }
  g_q2_probe = true;
  g_probe_prev_yaw_mdeg = yaw;
  g_probe_yaw_mdeg = 0;
  g_status.probe_exit_error_01deg = -1800;
  g_status.probe_rate_01dps = rate;
  return true;
}

bool AcTest_StartArc(AcTest_ArcRoute route, int32_t cruise_mmps, int32_t rel_deg,
                     int32_t correction_rel_deg)
{
  int32_t yaw;
  int16_t rate;
  if (route > ARC_AC2_FIX || rel_deg < -180 || rel_deg > 180 || !read_probe_attitude(&yaw, &rate) ||
      !start(cruise_mmps, 0, route != ARC_BD_TEST, correction_rel_deg))
  {
    return false;
  }
  g_arc_start = true;
  g_ac2 = route == ARC_AC2_FIX;
  g_arc_origin_mdeg = yaw;
  g_arc_rel_deg = (int16_t)rel_deg;
  g_arc_phase_ms = HAL_GetTick();
  g_status.state = AC_TEST_CB_APPROACH;
  return true;
}

bool AcTest_SetEntryTurnAngle(int32_t angle_deg)
{
  if (active() || angle_deg < 0 || angle_deg > 90)
  {
    return false;
  }
  g_entry_turn_01deg = (int16_t)(angle_deg * 10);
  return true;
}

void AcTest_Task(void)
{
  if (!active())
  {
    return;
  }
  LineTrack_Status line;
  LineTrack_GetStatus(&line);
  g_status.bitmap = line.bitmap;
  uint32_t now = HAL_GetTick();
  g_status.elapsed_ms = now - g_start_ms;
  if (g_arc_start && (g_status.state == AC_TEST_CB_APPROACH ||
                    g_status.state == AC_TEST_CB_TRACKING))
  {
    int32_t yaw;
    int16_t rate;
    if (!read_probe_attitude(&yaw, &rate)) { finish(AC_TEST_FAULT); return; }
    if (g_status.state == AC_TEST_CB_APPROACH)
    {
      HeadingHold_GetStatus(&g_status.heading);
      if (g_status.heading.state != HEADING_HOLD_RUNNING) { finish(AC_TEST_FAULT); return; }
      if (!Grayscale_IsAllWhite(line.bitmap))
      {
        HeadingHold_Stop();
        if (!LineTrack_TakeOver(g_cruise_mmps, g_status.heading.base_mmps, LINE_ENTRY_FREE))
        {
          finish(AC_TEST_FAULT);
          return;
        }
        g_status.state = AC_TEST_CB_TRACKING;
        g_arc_phase_ms = now;
      }
      else if ((uint32_t)(now - g_arc_phase_ms) >= BD_TEST_ENTRY_TIMEOUT_MS)
      {
        finish(AC_TEST_TIMEOUT);
      }
      return;
    }
    if (g_status.state == AC_TEST_CB_TRACKING)
    {
      /* scope7在首弧显示距离对角线目标的误差、实时角速度及循迹输出。 */
      g_status.heading.error_01deg = (int16_t)(wrap_mdeg(
          g_arc_origin_mdeg + g_arc_rel_deg * 1000 - yaw) / 100);
      g_status.heading.rate_01dps = rate;
      g_status.heading.base_mmps = line.base_mmps;
      g_status.heading.dv_mmps = line.dv_mmps;
      if (line.state != LINE_TRACK_RUNNING) { finish(AC_TEST_FAULT); return; }
      if (Grayscale_IsAllWhite(line.bitmap))
      {
        LineTrack_Stop();
        if (!HeadingHold_TakeOver(g_cruise_mmps,
            wrap_mdeg(g_arc_origin_mdeg + g_arc_rel_deg * 1000), line.base_mmps))
        {
          finish(AC_TEST_FAULT);
          return;
        }
        g_status.state = AC_TEST_RUNNING;
        g_arc_phase_ms = now;
        HeadingHold_GetStatus(&g_status.heading);
      }
      else if ((uint32_t)(now - g_arc_phase_ms) >= BD_TEST_ARC_TIMEOUT_MS)
      {
        finish(AC_TEST_TIMEOUT);
      }
      return;
    }
  }
  if (g_q2_probe)
  {
    int32_t yaw;
    if (!read_probe_attitude(&yaw, &g_status.probe_rate_01dps))
    {
      finish(AC_TEST_FAULT);
      return;
    }
    g_probe_yaw_mdeg += wrap_mdeg(yaw - g_probe_prev_yaw_mdeg);
    g_probe_prev_yaw_mdeg = yaw;
    g_status.probe_yaw_01deg = g_probe_yaw_mdeg / 100;
    g_status.probe_exit_error_01deg = (int16_t)(wrap_mdeg(-180000 - g_probe_yaw_mdeg) / 100);
    g_status.probe_line = line;
    if (g_status.state == AC_TEST_TRACKING)
    {
      g_status.probe_arc_ms = g_status.elapsed_ms - g_status.line_elapsed_ms;
    }
  }
  if (g_status.state == AC_TEST_TRACKING)
  {
    /* 仅本段巡线采用全白即停，不等待通用循迹的300ms丢线保护。 */
    if (Grayscale_IsAllWhite(g_status.bitmap))
    {
      finish(AC_TEST_TRACK_COMPLETE);
    }
    else if (line.state != LINE_TRACK_RUNNING)
    {
      finish(AC_TEST_FAULT);
    }
    else if (g_q2_probe && g_status.probe_arc_ms >= Q2_PROBE_ARC_TIMEOUT_MS)
    {
      finish(AC_TEST_TIMEOUT);
    }
    else if (g_arc_start && (uint32_t)(now - g_arc_phase_ms) >= BD_TEST_ARC_TIMEOUT_MS)
    {
      finish(AC_TEST_TIMEOUT);
    }
    return;
  }
  /* 仅两条出弧修正试验忽略对角线开始时的残留黑线，普通 bdtest 仍然触线即停。 */
  bool guarded = g_arc_start && g_correct_after_line &&
                 (uint32_t)(now - g_arc_phase_ms) < ARC_TEST_CAPTURE_GUARD_MS;
  if (g_status.state == AC_TEST_RUNNING && !guarded && !Grayscale_IsAllWhite(g_status.bitmap))
  {
    g_status.line_elapsed_ms = g_status.elapsed_ms;
    if (g_q2_probe)
    {
      HeadingHold_GetStatus(&g_status.heading);
      if (g_status.heading.state != HEADING_HOLD_RUNNING)
      {
        finish(AC_TEST_FAULT);
        return;
      }
      HeadingHold_Stop();
      if (!LineTrack_TakeOver(g_cruise_mmps, g_status.heading.base_mmps, LINE_ENTRY_FREE))
      {
        finish(AC_TEST_FAULT);
        return;
      }
      g_status.probe_line.base_mmps = g_status.heading.base_mmps;
      g_status.probe_line.dv_mmps = g_status.heading.dv_mmps;
      g_status.state = AC_TEST_TRACKING;
      return;
    }
    if (!g_correct_after_line)
    {
      finish(AC_TEST_LINE_REACHED);
      return;
    }
    bool target_set;
    if (g_arc_start)
    {
      /* 使用本次首弧起点的航向，不能用出弧时的航向重新置零。 */
      target_set = HeadingHold_SetTightAbsoluteTarget(
          wrap_mdeg(g_arc_origin_mdeg + g_correction_rel_deg * 1000));
    }
    else { target_set = HeadingHold_SetTightRelativeTarget(g_correction_rel_deg); }
    if (!target_set)
    {
      finish(AC_TEST_FAULT);
      return;
    }
    /* 不停车、不重新启动航向外环，仅切换目标角。 */
    g_correction_start_ms = now;
    g_status.state = AC_TEST_CORRECTING;
    HeadingHold_GetStatus(&g_status.heading);
    g_correction_initial_error = g_status.heading.error_01deg;
    return;
  }
  HeadingHold_GetStatus(&g_status.heading);
  if (g_q2_probe)
  {
    g_status.probe_line.base_mmps = g_status.heading.base_mmps;
    g_status.probe_line.dv_mmps = g_status.heading.dv_mmps;
  }
  if (g_status.heading.state != HEADING_HOLD_RUNNING)
  {
    finish(AC_TEST_FAULT);
    return;
  }
  if (g_status.state == AC_TEST_RUNNING)
  {
    uint32_t elapsed = g_arc_start ? now - g_arc_phase_ms : g_status.elapsed_ms;
    uint32_t timeout = g_arc_start ? BD_TEST_STRAIGHT_TIMEOUT_MS :
        (g_q2_probe ? Q2_PROBE_STRAIGHT_TIMEOUT_MS : AC_TEST_TIMEOUT_MS);
    if (elapsed >= timeout)
    {
      finish(AC_TEST_TIMEOUT);
    }
    return;
  }

  g_status.correction_elapsed_ms = now - g_correction_start_ms;
  if (g_status.correction_elapsed_ms >= AC_TEST_CORRECTION_TIMEOUT_MS)
  {
    finish(AC_TEST_TIMEOUT);
    return;
  }
  int16_t gate = g_entry_turn_01deg;
  bool right = g_arc_start && !g_ac2;
  uint8_t mask = right ? TRACK_ENTRY_D_MASK : TRACK_ENTRY_C_MASK;
  if (TrackEntry_Ready(g_correction_initial_error, g_status.heading.error_01deg, gate, g_status.bitmap, mask))
  {
    HeadingHold_Stop();
    LineTrack_Entry entry = right ? LINE_ENTRY_RIGHT : LINE_ENTRY_LEFT;
    if (!LineTrack_TakeOver(g_cruise_mmps, g_status.heading.base_mmps, entry))
    {
      finish(AC_TEST_FAULT);
      return;
    }
    g_status.state = AC_TEST_TRACKING;
    if (g_arc_start) { g_arc_phase_ms = now; }
  }
}

void AcTest_Release(void)
{
  if (active())
  {
    g_status.elapsed_ms = HAL_GetTick() - g_start_ms;
    g_status.state = AC_TEST_CANCELLED;
  }
}

void AcTest_GetStatus(AcTest_Status *out)
{
  if (out != NULL)
  {
    *out = g_status;
  }
}
