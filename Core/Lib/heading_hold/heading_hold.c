#include "heading_hold.h"
#include "heading_hold_config.h"
#include "chassis.h"
#include "chassis_config.h"
#include "imu_attitude.h"
#include "main.h"
#include <stddef.h>

#define HEADING_KP_MAX_MILLI 20000
#define HEADING_KD_MAX_MILLI 2000

static uint8_t g_state = HEADING_HOLD_IDLE;
static int32_t g_kp = HEADING_KP_MILLI;
static int32_t g_kd = HEADING_KD_MILLI;
static int16_t g_cruise;
static int16_t g_base;
static bool g_turning, g_settling;
static bool g_tight;
static int32_t g_turn_prev_yaw;
static uint32_t g_turn_start_ms, g_turn_timeout_ms, g_settle_start_ms;
static int32_t g_target_mdeg;
static int32_t g_start_yaw_mdeg;
static int32_t g_err_mdeg;
static int32_t g_rate_mdps;
static uint32_t g_sample_ts;
static uint32_t g_last_ms;

enum { STEP_IDLE, STEP_STRAIGHT, STEP_TURN, STEP_DONE, STEP_CANCEL, STEP_FAULT };
enum { STEP_SWITCH_MS = 800, STEP_END_MS = 2800 };
static HeadingStep_Status g_step;
static uint32_t g_step_start;
static int16_t g_step_angle;
static int16_t g_step_kp = HEADING_KP_MILLI, g_step_kd = HEADING_KD_MILLI;
static int16_t g_step_slew = CHASSIS_DV_STEP_MMPS, g_step_floor = HEADING_BASE_MIN_MMPS;

static int32_t clamp_sym(int32_t value, int32_t lim)
{
  return value > lim ? lim : (value < -lim ? -lim : value);
}

static int32_t wrap_mdeg(int32_t angle_mdeg)
{
  if (angle_mdeg >= 180000)
  {
    return angle_mdeg - 360000;
  }
  if (angle_mdeg < -180000)
  {
    return angle_mdeg + 360000;
  }
  return angle_mdeg;
}

static bool read_attitude(int32_t *yaw_mdeg, int32_t *rate_mdps, uint32_t *ts_ms)
{
  ImuAttitude_Sample s;
  if (!ImuAttitude_GetLatest(&s) || !s.calibrated || !s.heading_continuous)
  {
    return false;
  }
  float rate = s.yaw_rate_valid ? s.yaw_rate_dps : s.gyro_dps[2];
  *yaw_mdeg = (int32_t)(s.yaw_deg * 1000.0f) * HEADING_YAW_SIGN;
  *rate_mdps = (int32_t)(rate * 1000.0f) * HEADING_YAW_SIGN;
  *ts_ms = s.timestamp_ms;
  return true;
}

static bool start(int32_t cruise_mmps, int32_t angle_mdeg, int32_t initial_base_mmps, bool takeover)
{
  int32_t yaw;
  int32_t rate;
  uint32_t ts;

  if (cruise_mmps < CHASSIS_CRUISE_MIN_MMPS || cruise_mmps > CHASSIS_CRUISE_MAX_MMPS ||
      angle_mdeg < -180000 || angle_mdeg > 180000 ||
      initial_base_mmps <= 0 || initial_base_mmps > cruise_mmps)
  {
    return false;
  }
  if (!read_attitude(&yaw, &rate, &ts))
  {
    return false;
  }

  g_cruise = (int16_t)cruise_mmps;
  g_start_yaw_mdeg = yaw;
  g_tight = false;
  g_turning = false;
  g_target_mdeg = wrap_mdeg(takeover ? angle_mdeg : yaw + angle_mdeg);
  g_err_mdeg = wrap_mdeg(g_target_mdeg - yaw);
  g_rate_mdps = rate;
  g_base = (int16_t)initial_base_mmps;
  g_sample_ts = ts;
  g_last_ms = HAL_GetTick();

  if (!takeover)
  {
    Chassis_Reset();
    if (!Chassis_Drive(cruise_mmps, 0))
    {
      g_state = HEADING_HOLD_FAULT;
      return false;
    }
  }
  g_state = HEADING_HOLD_RUNNING;
  return true;
}

bool HeadingHold_Start(int32_t cruise_mmps, int32_t rel_deg)
{
  if (rel_deg < -180 || rel_deg > 180) { return false; }
  return start(cruise_mmps, rel_deg * 1000, cruise_mmps, false);
}

bool HeadingHold_TakeOver(int32_t cruise_mmps, int32_t target_mdeg, int32_t initial_base_mmps)
{
  return start(cruise_mmps, target_mdeg, initial_base_mmps, true);
}

bool HeadingHold_SetAbsoluteTarget(int32_t target_mdeg)
{
  int32_t yaw, rate;
  uint32_t ts;
  if (g_state != HEADING_HOLD_RUNNING || g_turning || target_mdeg < -180000 || target_mdeg > 180000 ||
      !read_attitude(&yaw, &rate, &ts))
  {
    return false;
  }
  /* 只更新目标和误差，保留速度PI、底盘差速、采样时间戳及调度相位。 */
  g_target_mdeg = wrap_mdeg(target_mdeg);
  g_tight = false;
  g_err_mdeg = wrap_mdeg(g_target_mdeg - yaw);
  g_rate_mdps = rate;
  return true;
}

bool HeadingHold_SetRelativeTarget(int32_t rel_deg)
{
  if (rel_deg < -180 || rel_deg > 180) { return false; }
  return HeadingHold_SetAbsoluteTarget(wrap_mdeg(g_start_yaw_mdeg + rel_deg * 1000));
}

bool HeadingHold_SetTightAbsoluteTarget(int32_t target_mdeg)
{
  if (HeadingStep_Active() || !HeadingHold_SetAbsoluteTarget(target_mdeg)) { return false; }
  g_tight = true;
  return true;
}

bool HeadingHold_SetTightRelativeTarget(int32_t rel_deg)
{
  if (rel_deg < -180 || rel_deg > 180) { return false; }
  return HeadingHold_SetTightAbsoluteTarget(wrap_mdeg(g_start_yaw_mdeg + rel_deg * 1000));
}

bool HeadingHold_StartTurn(int32_t angle_deg)
{
  int32_t yaw, rate;
  uint32_t ts;
  if (angle_deg == 0 || angle_deg < -HEADING_TURN_MAX_DEG || angle_deg > HEADING_TURN_MAX_DEG ||
      !read_attitude(&yaw, &rate, &ts))
  {
    return false;
  }
  /* 不将360度目标归一化为0；每帧累计跨越±180度后的实际角度差。 */
  Chassis_Stop();
  g_cruise = 0;
  g_base = 0;
  g_turning = true;
  g_settling = false;
  g_turn_prev_yaw = yaw;
  g_err_mdeg = angle_deg * 1000;
  g_rate_mdps = rate;
  g_sample_ts = ts;
  g_last_ms = HAL_GetTick();
  g_turn_start_ms = g_last_ms;
  uint32_t magnitude = (uint32_t)(angle_deg < 0 ? -angle_deg : angle_deg);
  g_turn_timeout_ms = HEADING_TURN_TIMEOUT_BASE_MS + magnitude * HEADING_TURN_TIMEOUT_PER_DEG_MS;
  g_state = HEADING_HOLD_RUNNING;
  return true;
}

bool HeadingStep_Active(void)
{
  return g_step.state == STEP_STRAIGHT || g_step.state == STEP_TURN;
}

const HeadingStep_Status *HeadingStep_StatusView(void)
{
  return &g_step;
}

bool HeadingStep_Start(int32_t cruise_mmps, int32_t angle_deg)
{
  if (g_state == HEADING_HOLD_RUNNING || angle_deg == 0 || angle_deg < -90 || angle_deg > 90 ||
      cruise_mmps > 600 || !HeadingHold_Start(cruise_mmps, 0)) { return false; }
  g_step_start = g_last_ms;
  g_step_angle = (int16_t)angle_deg;
  g_step = (HeadingStep_Status){.state = STEP_STRAIGHT, .base_mmps = g_base};
  return true;
}

bool HeadingStep_SetLimits(int32_t step_mmps, int32_t floor_mmps)
{
  if (HeadingStep_Active() || step_mmps < 1 || step_mmps > 60 ||
      floor_mmps < CHASSIS_BASE_MIN_MMPS || floor_mmps > 400) { return false; }
  g_step_slew = (int16_t)step_mmps;
  g_step_floor = (int16_t)floor_mmps;
  return true;
}

static void finish_step(uint8_t state)
{
  g_step.state = state;
  g_step.dv_mmps = g_step.base_mmps = 0;
  g_state = state == STEP_FAULT ? HEADING_HOLD_FAULT :
            (state == STEP_DONE ? HEADING_HOLD_DONE : HEADING_HOLD_IDLE);
  Chassis_Stop();
}

void HeadingHold_Stop(void)
{
  if (HeadingStep_Active()) { finish_step(STEP_CANCEL); }
  if (g_state == HEADING_HOLD_RUNNING || g_turning)
  {
    g_state = HEADING_HOLD_IDLE;
  }
  g_turning = false;
}

static bool valid_gains(int32_t kp_milli, int32_t kd_milli)
{
  return kp_milli >= 0 && kp_milli <= HEADING_KP_MAX_MILLI &&
         kd_milli >= 0 && kd_milli <= HEADING_KD_MAX_MILLI;
}

bool HeadingStep_SetGains(int32_t kp_milli, int32_t kd_milli)
{
  if (HeadingStep_Active() || !valid_gains(kp_milli, kd_milli)) { return false; }
  g_step_kp = (int16_t)kp_milli;
  g_step_kd = (int16_t)kd_milli;
  return true;
}

bool HeadingHold_SetGains(int32_t kp_milli, int32_t kd_milli)
{
  if (!valid_gains(kp_milli, kd_milli)) { return false; }
  g_kp = kp_milli;
  g_kd = kd_milli;
  return true;
}

void HeadingHold_Task(void)
{
  int32_t yaw;
  int32_t rate;
  uint32_t ts;

  if (g_state != HEADING_HOLD_RUNNING)
  {
    return;
  }

  uint32_t now = HAL_GetTick();
  bool testing = HeadingStep_Active();
  if (testing)
  {
    /* 限时先于控制节拍及 IMU 新帧检查，蓝牙中断不延长测试。 */
    uint32_t elapsed = now - g_step_start;
    g_step.elapsed_ms = elapsed >= STEP_END_MS ? STEP_END_MS : (uint16_t)elapsed;
    if (elapsed >= STEP_END_MS)
    {
      finish_step(STEP_DONE);
      return;
    }
    if (elapsed >= STEP_SWITCH_MS && g_step.state == STEP_STRAIGHT)
    {
      if (!HeadingHold_SetRelativeTarget(g_step_angle))
      {
        finish_step(STEP_FAULT);
        return;
      }
      g_step.target_01deg = g_step_angle * 10;
      g_step.state = STEP_TURN;
    }
  }
  if ((uint32_t)(now - g_last_ms) < HEADING_PERIOD_MS)
  {
    return;
  }
  if (g_turning && (uint32_t)(now - g_turn_start_ms) >= g_turn_timeout_ms)
  {
    g_state = HEADING_HOLD_TIMEOUT;
    Chassis_Stop();
    return;
  }

  if (!read_attitude(&yaw, &rate, &ts) || (testing && (uint32_t)(HAL_GetTick() - ts) > 30U))
  {
    if (testing) { finish_step(STEP_FAULT); return; }
    g_state = HEADING_HOLD_FAULT;
    Chassis_Stop();
    return;
  }
  if (ts == g_sample_ts)
  {
    /* IMU 本拍尚未更新，1 ms 后补检，避免白等整周期造成 10 ms 断档。 */
    g_last_ms = now - (HEADING_PERIOD_MS - 1U);
    return;
  }
  /* 锁相到 IMU 样本时间戳，每 5 ms 仅调用一次浮点姿态解算且零相位滞后。 */
  g_sample_ts = ts;
  g_last_ms = ts;

  int32_t e;
  if (g_turning)
  {
    e = g_err_mdeg - wrap_mdeg(yaw - g_turn_prev_yaw);
    g_turn_prev_yaw = yaw;
  }
  else
  {
    e = wrap_mdeg(g_target_mdeg - yaw);
  }
  g_err_mdeg = e;
  g_rate_mdps = rate;

  if (g_turning)
  {
    if (e >= -HEADING_TURN_TOLERANCE_MDEG && e <= HEADING_TURN_TOLERANCE_MDEG &&
        rate >= -HEADING_TURN_STOP_RATE_MDPS && rate <= HEADING_TURN_STOP_RATE_MDPS)
    {
      if (!g_settling)
      {
        g_settling = true;
        g_settle_start_ms = now;
      }
      else if ((uint32_t)(now - g_settle_start_ms) >= HEADING_TURN_SETTLE_MS)
      {
        g_state = HEADING_HOLD_DONE;
        Chassis_Stop();
        return;
      }
    }
    else
    {
      g_settling = false;
    }
  }

  /* kp <= 20000, |e| <= 180000 -> kp * (e / 10) <= 3.6e8；kd <= 2000, rate_c 限幅防溢出。 */
  int32_t rate_c = clamp_sym(rate / 10, 100000);
  int32_t control_e = clamp_sym(e, 180000);
  int32_t kp = testing ? g_step_kp : g_kp;
  int32_t kd = testing ? g_step_kd : g_kd;
  int32_t omega = clamp_sym((kp * (control_e / 10)) / 100 - (kd * rate_c) / 100, 400000);
  /* dv = ω[mdps] × (B/2) × π / 180000 ≈ (ω / 10) × (HALF_TRACK × 17453 / 100) / 1000000；取负：e > 0 左转。 */
  int32_t dv = -((omega / 10) * (CHASSIS_HALF_TRACK_MM * 17453 / 100)) / 1000000;

  bool driven;
  if (g_turning)
  {
    g_base = 0;
    driven = Chassis_TurnInPlace(dv, HEADING_TURN_WHEEL_LIMIT_MMPS);
  }
  else
  {
    int32_t abs_e = e < 0 ? -e : e;
    int16_t floor = g_tight ? CHASSIS_BASE_MIN_MMPS : HEADING_BASE_MIN_MMPS;
    if (testing) { floor = g_step_floor; }
    if (floor > g_cruise) { floor = g_cruise; }
    g_base = (int16_t)Chassis_Base(g_cruise, (HEADING_SLOW_PER_DEG * abs_e) / 1000);
    if (g_base < floor) { g_base = floor; }
    driven = Chassis_DriveWithLimits(g_base, dv, testing ? g_step_slew : CHASSIS_DV_STEP_MMPS, g_tight);
    if (testing)
    {
      g_step.yaw_01deg = (int16_t)(wrap_mdeg(yaw - g_start_yaw_mdeg) / 100);
      g_step.rate_01dps = (int16_t)(rate / 100);
      g_step.dv_mmps = (int16_t)Chassis_Dv();
      g_step.base_mmps = g_base;
    }
  }
  if (!driven)
  {
    if (testing) { finish_step(STEP_FAULT); return; }
    g_state = HEADING_HOLD_FAULT;
  }
}

void HeadingHold_GetStatus(HeadingHold_Status *out)
{
  if (out == NULL)
  {
    return;
  }
  if (g_state == HEADING_HOLD_RUNNING || (g_turning && g_state != HEADING_HOLD_IDLE))
  {
    out->error_01deg = (int16_t)clamp_sym(g_err_mdeg / 100, 32767);
    out->rate_01dps = (int16_t)(g_rate_mdps / 100);
    out->dv_mmps = (int16_t)Chassis_Dv();
    out->base_mmps = (int16_t)g_base;
    out->state = g_state;
    return;
  }

  int32_t yaw = 0;
  int32_t rate = 0;
  uint32_t ts = 0U;
  (void)read_attitude(&yaw, &rate, &ts);
  out->error_01deg = (int16_t)(yaw / 100);
  out->rate_01dps = (int16_t)(rate / 100);
  out->dv_mmps = 0;
  out->base_mmps = 0;
  out->state = g_state;
}
