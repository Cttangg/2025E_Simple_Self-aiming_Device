#include "square_track.h"
#include "square_track_config.h"
#include "chassis.h"
#include "chassis_config.h"
#include "line_track.h"
#include "motor.h"
#include "main.h"
#include <stddef.h>

/* 180 / pi 放大 1000 倍（定点数计算，避免引入浮点库膨胀）。 */
#define RAD_TO_01DEG_NUM 573

static SquareTrack_State g_state = SQUARE_IDLE;
static SquareTrack_Error g_error = SQUARE_ERR_NONE;

/* 在线 RAM 可调参数，重启后恢复 config 初值。 */
static int32_t g_turn_outer_mmps = SQUARE_TRACK_TURN_OUTER_MMPS;
static int32_t g_turn_inner_mmps = SQUARE_TRACK_TURN_INNER_MMPS;
static int32_t g_blind_deg = SQUARE_TRACK_BLIND_DEG;
static uint8_t g_trigger_mode = SQUARE_TRACK_DEFAULT_TRIGGER;
static uint8_t g_capture_mask = SQUARE_TRACK_CAPTURE_MASK;
static int32_t g_edge_min_mm = SQUARE_TRACK_EDGE_MIN_MM;

/* 运行期状态。 */
static uint8_t g_target_laps;
static uint8_t g_corner_cnt;
static int32_t g_cruise_mmps;
static int32_t g_finish_mm;
static int32_t g_edge_mm;
static int16_t g_turn_01deg;
static int16_t g_decel_base_mmps;
static int64_t g_start_counts;
static int64_t g_edge_counts_ref;
static int64_t g_s1_counts;
static int64_t g_turn_left_ref;
static int64_t g_turn_right_ref;
static uint32_t g_run_start_ms;
static uint32_t g_elapsed_ms;
static uint32_t g_last_ms;
static uint32_t g_turn_start_ms;
static uint32_t g_decel_start_ms;
static uint16_t g_trigger_ms;
static uint16_t g_lift_ms;

static bool read_encoder_counts(int64_t *left_out, int64_t *right_out)
{
  Motor_SpeedSample left = {0};
  Motor_SpeedSample right = {0};
  if (Motor_GetSpeedSample(MOTOR_1, &left) != MOTOR_OK ||
      Motor_GetSpeedSample(MOTOR_2, &right) != MOTOR_OK)
  {
    return false;
  }
  *left_out = left.total_counts;
  *right_out = right.total_counts;
  return true;
}

static int32_t counts_to_mm(int64_t counts)
{
  return (int32_t)((counts * 10) / SQUARE_TRACK_COUNTS_PER_MM_X10);
}

static int16_t diff_counts_to_01deg(int64_t diff_counts)
{
  /* theta_01deg = (diff_mm / B_eff) * 573 */
  int64_t diff_mm_x10 = (diff_counts * 100) / SQUARE_TRACK_COUNTS_PER_MM_X10;
  int64_t angle = (diff_mm_x10 * RAD_TO_01DEG_NUM) / (10 * SQUARE_TRACK_EFF_TRACK_MM);
  if (angle > 32767)
  {
    return 32767;
  }
  if (angle < -32768)
  {
    return -32768;
  }
  return (int16_t)angle;
}

static int32_t clamp_i32(int32_t value, int32_t lo, int32_t hi)
{
  if (value < lo)
  {
    return lo;
  }
  if (value > hi)
  {
    return hi;
  }
  return value;
}

static void fail(SquareTrack_Error err)
{
  LineTrack_Stop();
  Chassis_Stop();
  g_elapsed_ms = HAL_GetTick() - g_run_start_ms;
  g_error = err;
  g_state = SQUARE_FAULT;
}

static void enter_decel(uint32_t now, int32_t current_base)
{
  LineTrack_Stop();
  g_decel_base_mmps = (int16_t)(current_base > CHASSIS_TIGHT_WHEEL_MIN_MMPS ?
                                current_base : CHASSIS_TIGHT_WHEEL_MIN_MMPS);
  g_decel_start_ms = now;
  g_state = SQUARE_DECEL;
}

static void enter_turn(uint32_t now, int64_t left, int64_t right)
{
  int64_t avg = (left + right) / 2;
  if (g_corner_cnt == 0U)
  {
    g_s1_counts = avg;
  }
  else if (g_corner_cnt == 1U)
  {
    int32_t full_edge = counts_to_mm(avg - g_edge_counts_ref);
    int32_t first_edge = counts_to_mm(g_s1_counts - g_start_counts);
    g_finish_mm = clamp_i32(full_edge - first_edge,
                            SQUARE_TRACK_FINISH_MIN_MM,
                            SQUARE_TRACK_FINISH_MAX_MM);
  }

  LineTrack_Stop();
  g_turn_left_ref = left;
  g_turn_right_ref = right;
  g_turn_01deg = 0;
  g_turn_start_ms = now;
  g_trigger_ms = 0U;
  g_state = SQUARE_TURN;
}

bool SquareTrack_Active(void)
{
  return g_state == SQUARE_LINE || g_state == SQUARE_TURN ||
         g_state == SQUARE_FINISH || g_state == SQUARE_DECEL;
}

bool SquareTrack_SetTurnProfile(int32_t outer_mmps, int32_t inner_mmps, int32_t blind_deg)
{
  if (SquareTrack_Active())
  {
    return false;
  }
  if (outer_mmps < CHASSIS_CRUISE_MIN_MMPS || outer_mmps > CHASSIS_CRUISE_MAX_MMPS ||
      inner_mmps < CHASSIS_TIGHT_WHEEL_MIN_MMPS || inner_mmps >= outer_mmps ||
      blind_deg < 10 || blind_deg > 100)
  {
    return false;
  }
  g_turn_outer_mmps = outer_mmps;
  g_turn_inner_mmps = inner_mmps;
  g_blind_deg = blind_deg;
  return true;
}

bool SquareTrack_SetTrigger(uint8_t mode, uint8_t capture_mask, int32_t edge_min_mm)
{
  if (SquareTrack_Active())
  {
    return false;
  }
  if ((mode != SQUARE_TRACK_TRIGGER_LOST && mode != SQUARE_TRACK_TRIGGER_LEFT_BLACK) ||
      capture_mask == 0U || edge_min_mm < 100 || edge_min_mm > 950)
  {
    return false;
  }
  g_trigger_mode = mode;
  g_capture_mask = capture_mask;
  g_edge_min_mm = edge_min_mm;
  return true;
}

bool SquareTrack_Start(uint8_t laps, int32_t cruise_mmps)
{
  if (laps > SQUARE_TRACK_MAX_LAPS ||
      cruise_mmps < SQUARE_TRACK_CRUISE_MIN_MMPS ||
      cruise_mmps > SQUARE_TRACK_CRUISE_MAX_MMPS)
  {
    return false;
  }

  int64_t left = 0;
  int64_t right = 0;
  if (!read_encoder_counts(&left, &right))
  {
    return false;
  }

  LineTrack_Status line = {0};
  LineTrack_GetStatus(&line);
  if ((line.bitmap & SQUARE_TRACK_LIFT_MASK) == SQUARE_TRACK_LIFT_MASK)
  {
    return false;
  }

  if (!LineTrack_Start(cruise_mmps))
  {
    return false;
  }

  uint32_t now = HAL_GetTick();
  g_target_laps = laps;
  g_corner_cnt = 0U;
  g_cruise_mmps = cruise_mmps;
  g_finish_mm = laps == 0U ? SQUARE_TRACK_SINGLE_EXIT_MM : SQUARE_TRACK_FINISH_DEFAULT_MM;
  g_start_counts = (left + right) / 2;
  g_edge_counts_ref = g_start_counts;
  g_s1_counts = g_start_counts;
  g_edge_mm = 0;
  g_turn_01deg = 0;
  g_run_start_ms = now;
  g_elapsed_ms = 0U;
  g_last_ms = now;
  g_trigger_ms = 0U;
  g_lift_ms = 0U;
  g_error = SQUARE_ERR_NONE;
  g_state = SQUARE_LINE;
  return true;
}

void SquareTrack_Stop(void)
{
  if (!SquareTrack_Active())
  {
    return;
  }
  fail(SQUARE_ERR_CANCEL);
}

void SquareTrack_Task(void)
{
  if (!SquareTrack_Active())
  {
    return;
  }

  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - g_last_ms) < SQUARE_TRACK_PERIOD_MS)
  {
    return;
  }
  g_last_ms += SQUARE_TRACK_PERIOD_MS;
  if ((uint32_t)(now - g_last_ms) >= SQUARE_TRACK_PERIOD_MS)
  {
    g_last_ms = now;
  }

  g_elapsed_ms = now - g_run_start_ms;
  uint32_t max_ms = g_target_laps == 0U ?
      SQUARE_TRACK_SINGLE_TIMEOUT_MS :
      (uint32_t)g_target_laps * SQUARE_TRACK_LAP_TIMEOUT_MS;
  if (g_elapsed_ms >= max_ms)
  {
    fail(SQUARE_ERR_TOTAL_TIMEOUT);
    return;
  }

  int64_t left = 0;
  int64_t right = 0;
  if (!read_encoder_counts(&left, &right))
  {
    fail(SQUARE_ERR_CHASSIS);
    return;
  }

  LineTrack_Status line = {0};
  LineTrack_GetStatus(&line);

  /* 全黑/拎起保护：最左与最右同时见黑持续超阈值则立即停机。 */
  if (g_state != SQUARE_DECEL)
  {
    if ((line.bitmap & SQUARE_TRACK_LIFT_MASK) == SQUARE_TRACK_LIFT_MASK)
    {
      g_lift_ms += SQUARE_TRACK_PERIOD_MS;
      if (g_lift_ms >= SQUARE_TRACK_LIFT_CONFIRM_MS)
      {
        fail(SQUARE_ERR_LIFT);
        return;
      }
    }
    else
    {
      g_lift_ms = 0U;
    }
  }

  if (g_state == SQUARE_LINE)
  {
    g_edge_mm = counts_to_mm((left + right) / 2 - g_edge_counts_ref);
    int32_t min_edge = g_corner_cnt == 0U ? SQUARE_TRACK_FIRST_EDGE_MIN_MM : g_edge_min_mm;

    bool corner_hit = false;
    uint16_t confirm_ms = SQUARE_TRACK_LEFT_CONFIRM_MS;
    if (g_trigger_mode == SQUARE_TRACK_TRIGGER_LOST)
    {
      corner_hit = (line.bitmap == 0U);
      confirm_ms = SQUARE_TRACK_LOST_CONFIRM_MS;
    }
    else
    {
      corner_hit = ((line.bitmap & SQUARE_TRACK_LEFT_CORNER_MASK) == SQUARE_TRACK_LEFT_CORNER_MASK) &&
                   ((line.bitmap & SQUARE_TRACK_RIGHT_WHITE_MASK) == 0U);
    }

    if (g_edge_mm >= min_edge && corner_hit)
    {
      g_trigger_ms += SQUARE_TRACK_PERIOD_MS;
      if (g_trigger_ms >= confirm_ms)
      {
        enter_turn(now, left, right);
        return;
      }
    }
    else
    {
      g_trigger_ms = 0U;
    }

    if (line.state == LINE_TRACK_LOST)
    {
      fail(SQUARE_ERR_LOST);
      return;
    }
    if (line.state == LINE_TRACK_FAULT)
    {
      fail(SQUARE_ERR_CHASSIS);
      return;
    }
    return;
  }

  if (g_state == SQUARE_TURN)
  {
    uint32_t turn_ms = now - g_turn_start_ms;
    int64_t diff = (right - g_turn_right_ref) - (left - g_turn_left_ref);
    g_turn_01deg = diff_counts_to_01deg(diff);

    if (turn_ms >= SQUARE_TRACK_TURN_TIMEOUT_MS)
    {
      fail(SQUARE_ERR_TURN_TIMEOUT);
      return;
    }
    if (g_turn_01deg >= SQUARE_TRACK_TURN_MAX_DEG * 10)
    {
      fail(SQUARE_ERR_OVER_TURN);
      return;
    }

    /* 外轮保持近似恒速，压低内轮速度（不降到 0）：dv < 0 左转。 */
    int32_t base = (g_turn_outer_mmps + g_turn_inner_mmps) / 2;
    int32_t dv = -((g_turn_outer_mmps - g_turn_inner_mmps) / 2);
    if (!Chassis_DriveWithLimits(base, dv, SQUARE_TRACK_TURN_STEP_MMPS, true))
    {
      fail(SQUARE_ERR_CHASSIS);
      return;
    }

    /* 转过盲区角后，允许捕线掩码（默认 PIN1 = 0x02）捕捉黑线并切回循迹。 */
    if (g_turn_01deg >= g_blind_deg * 10 &&
        (line.bitmap & g_capture_mask) != 0U &&
        (line.bitmap & SQUARE_TRACK_LIFT_MASK) != SQUARE_TRACK_LIFT_MASK)
    {
      g_corner_cnt++;
      g_edge_counts_ref = (left + right) / 2;
      g_edge_mm = 0;

      int32_t takeover_base = base > g_cruise_mmps ? g_cruise_mmps : base;
      if (!LineTrack_TakeOver(g_cruise_mmps, takeover_base, LINE_ENTRY_LEFT))
      {
        fail(SQUARE_ERR_CHASSIS);
        return;
      }

      uint8_t target_corners = g_target_laps == 0U ? 1U : (uint8_t)(g_target_laps * 4U);
      if (g_corner_cnt >= target_corners)
      {
        if (g_target_laps == 0U)
        {
          g_finish_mm = SQUARE_TRACK_SINGLE_EXIT_MM;
        }
        g_state = SQUARE_FINISH;
      }
      else
      {
        g_state = SQUARE_LINE;
      }
    }
    return;
  }

  if (g_state == SQUARE_FINISH)
  {
    g_edge_mm = counts_to_mm((left + right) / 2 - g_edge_counts_ref);
    if (g_edge_mm >= g_finish_mm)
    {
      enter_decel(now, line.base_mmps > 0 ? line.base_mmps : g_cruise_mmps);
      return;
    }
    if (line.state == LINE_TRACK_LOST)
    {
      fail(SQUARE_ERR_LOST);
      return;
    }
    if (line.state == LINE_TRACK_FAULT)
    {
      fail(SQUARE_ERR_CHASSIS);
      return;
    }
    return;
  }

  if (g_state == SQUARE_DECEL)
  {
    uint32_t decel_ms = now - g_decel_start_ms;
    if (decel_ms >= SQUARE_TRACK_DECEL_MS)
    {
      Chassis_Stop();
      g_elapsed_ms = now - g_run_start_ms;
      g_state = SQUARE_DONE;
      return;
    }
    int32_t remain = (int32_t)(SQUARE_TRACK_DECEL_MS - decel_ms);
    int32_t next_base = (g_decel_base_mmps * remain) / (int32_t)SQUARE_TRACK_DECEL_MS;
    if (next_base < CHASSIS_TIGHT_WHEEL_MIN_MMPS)
    {
      next_base = CHASSIS_TIGHT_WHEEL_MIN_MMPS;
    }
    if (!Chassis_DriveWithLimits(next_base, 0, SQUARE_TRACK_TURN_STEP_MMPS, true))
    {
      fail(SQUARE_ERR_CHASSIS);
    }
  }
}

void SquareTrack_GetStatus(SquareTrack_Status *out)
{
  if (out == NULL)
  {
    return;
  }
  LineTrack_Status line = {0};
  LineTrack_GetStatus(&line);
  out->elapsed_ms = SquareTrack_Active() ? (HAL_GetTick() - g_run_start_ms) : g_elapsed_ms;
  out->edge_mm = g_edge_mm;
  out->turn_01deg = g_turn_01deg;
  out->err_01mm = line.error_01mm;
  out->dv_mmps = SquareTrack_Active() ? (int16_t)Chassis_Dv() : 0;
  out->base_mmps = g_state == SQUARE_TURN ?
      (int16_t)((g_turn_outer_mmps + g_turn_inner_mmps) / 2) : line.base_mmps;
  out->state = (uint8_t)g_state;
  out->error = (uint8_t)g_error;
  out->target_laps = g_target_laps;
  out->corner_cnt = g_corner_cnt;
  out->bitmap = line.bitmap;
}
