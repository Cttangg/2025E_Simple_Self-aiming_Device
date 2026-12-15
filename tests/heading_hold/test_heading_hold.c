#include "heading_hold.h"
#include "heading_hold_config.h"
#include "chassis_config.h"
#include "imu_attitude.h"
#include "motor.h"
#include "main.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t g_tick;
static ImuAttitude_Sample g_att;
static bool g_att_ok;
static int32_t g_motor_target[MOTOR_COUNT];
static uint32_t g_stop_all_calls;

uint32_t HAL_GetTick(void)
{
  return g_tick;
}

bool ImuAttitude_GetLatest(ImuAttitude_Sample *out)
{
  if (!g_att_ok)
  {
    return false;
  }
  *out = g_att;
  return true;
}

Motor_Result Motor_SetSpeed(Motor_Id id, int32_t target_milli)
{
  assert(id < MOTOR_COUNT);
  g_motor_target[id] = target_milli;
  return MOTOR_OK;
}

void Motor_StopAll(void)
{
  g_stop_all_calls++;
  g_motor_target[MOTOR_1] = g_motor_target[MOTOR_2] = 0;
}

static void reset_env(void)
{
  HeadingHold_Stop();
  assert(HeadingHold_SetGains(HEADING_KP_MILLI, HEADING_KD_MILLI));
  g_tick = 100U;
  memset(&g_att, 0, sizeof(g_att));
  g_att.calibrated = true;
  g_att.valid = true;
  g_att.heading_continuous = true;
  g_att.yaw_rate_valid = true;
  g_att.timestamp_ms = g_tick;
  g_att_ok = true;
  g_motor_target[MOTOR_1] = 0;
  g_motor_target[MOTOR_2] = 0;
  g_stop_all_calls = 0U;
}

static void step_5ms(float yaw_deg, float rate_dps)
{
  g_tick += HEADING_PERIOD_MS;
  g_att.yaw_deg = yaw_deg;
  g_att.yaw_rate_dps = rate_dps;
  g_att.gyro_dps[2] = rate_dps;
  g_att.timestamp_ms = g_tick;
  HeadingHold_Task();
}

static void test_uncalibrated_and_bounds(void)
{
  reset_env();
  g_att.calibrated = false;
  assert(!HeadingHold_Start(600, 0));

  g_att.calibrated = true;
  assert(!HeadingHold_Start(199, 0));
  assert(!HeadingHold_Start(801, 0));
  assert(!HeadingHold_Start(600, 181));
  assert(!HeadingHold_Start(600, -181));

  assert(!HeadingHold_SetGains(-1, 0));
  assert(!HeadingHold_SetGains(20001, 0));
  assert(!HeadingHold_SetGains(8000, -1));
  assert(!HeadingHold_SetGains(8000, 2001));
}

static void test_left_turn_and_slew_limit(void)
{
  HeadingHold_Status st;
  reset_env();
  g_att.yaw_deg = 0.0f;
  assert(HeadingHold_Start(600, 30));

  int16_t prev_dv = 0;
  for (uint32_t k = 0U; k < 10U; k++)
  {
    step_5ms(0.0f, 0.0f);
    HeadingHold_GetStatus(&st);
    assert(st.error_01deg == 300);
    int32_t delta = st.dv_mmps - prev_dv;
    if (delta < 0)
    {
      delta = -delta;
    }
    assert(delta <= CHASSIS_DV_STEP_MMPS);
    prev_dv = st.dv_mmps;
  }
  assert(st.dv_mmps < 0);
  assert(g_motor_target[MOTOR_2] > g_motor_target[MOTOR_1]);
}

static void test_wrap_around_180(void)
{
  HeadingHold_Status st;
  reset_env();
  g_att.yaw_deg = 170.0f;
  /* 目标 = wrap(170 + 20) = -170°，误差应为 +20° 向左转。 */
  assert(HeadingHold_Start(600, 20));
  step_5ms(170.0f, 0.0f);
  HeadingHold_GetStatus(&st);
  assert(st.error_01deg == 200);
  assert(st.dv_mmps < 0);
  assert(g_motor_target[MOTOR_2] > g_motor_target[MOTOR_1]);
}

static void test_heading_floor(void)
{
  HeadingHold_Status st;
  reset_env();
  assert(HeadingHold_Start(600, 72));
  for (unsigned i = 0; i < 13; ++i) { step_5ms(0.0f, 0.0f); }
  HeadingHold_GetStatus(&st);
  assert(st.base_mmps == 350 && st.dv_mmps == -250);

  reset_env();
  assert(HeadingHold_Start(250, -72));
  for (unsigned i = 0; i < 13; ++i) { step_5ms(0.0f, 0.0f); }
  HeadingHold_GetStatus(&st);
  assert(st.base_mmps == 250 && st.dv_mmps == 150);
}

static void test_rate_damping(void)
{
  HeadingHold_Status st0;
  HeadingHold_Status st1;

  /* 无角速度时的稳态差速。 */
  reset_env();
  assert(HeadingHold_Start(600, 5));
  for (uint32_t k = 0U; k < 5U; k++)
  {
    step_5ms(0.0f, 0.0f);
  }
  HeadingHold_GetStatus(&st0);

  /* 同误差下叠加正向角速度（已向左转），|dv| 应减小。 */
  reset_env();
  assert(HeadingHold_Start(600, 5));
  for (uint32_t k = 0U; k < 5U; k++)
  {
    step_5ms(0.0f, 80.0f);
  }
  HeadingHold_GetStatus(&st1);
  assert(st0.dv_mmps < 0);
  assert(st1.dv_mmps > st0.dv_mmps);
}

static void test_attitude_fault(void)
{
  HeadingHold_Status st;
  reset_env();
  assert(HeadingHold_Start(600, 0));
  step_5ms(0.0f, 0.0f);

  g_att.heading_continuous = false;
  step_5ms(0.0f, 0.0f);
  HeadingHold_GetStatus(&st);
  assert(st.state == HEADING_HOLD_FAULT);
  assert(g_stop_all_calls == 1U);
}

static void test_phase_lock_retry(void)
{
  HeadingHold_Status st;
  reset_env();
  g_att.yaw_deg = 0.0f;
  assert(HeadingHold_Start(600, 10));

  /* 第 5 ms 时 IMU 尚未刷新（timestamp 未变），第 6 ms 才刷新，应立刻补检并更新差速。 */
  g_tick += HEADING_PERIOD_MS;
  HeadingHold_Task();
  HeadingHold_GetStatus(&st);
  assert(st.dv_mmps == 0);

  g_tick += 1U;
  g_att.timestamp_ms = g_tick;
  HeadingHold_Task();
  HeadingHold_GetStatus(&st);
  assert(st.dv_mmps < 0);
}

static HeadingHold_Status status(void)
{
  HeadingHold_Status out;
  HeadingHold_GetStatus(&out);
  return out;
}

static float wrap_deg(float yaw)
{
  while (yaw >= 180.0f) yaw -= 360.0f;
  while (yaw < -180.0f) yaw += 360.0f;
  return yaw;
}

static void test_relative_turn_and_wrap(int direction, int degrees)
{
  reset_env();
  g_att.yaw_deg = 170.0f;
  assert(HeadingHold_StartTurn(direction * degrees));
  assert(status().error_01deg == direction * degrees * 10);
  assert(status().base_mmps == 0);
  /* 每5ms增加0.25度，即50度/秒；从非零航向开始，多次跨过±180度。 */
  for (int i = 1; i <= degrees * 4; ++i)
  {
    float yaw = wrap_deg(170.0f + (float)(direction * i) * 0.25f);
    step_5ms(yaw, (float)direction * 50.0f);
    assert(status().state == HEADING_HOLD_RUNNING);
    assert(g_motor_target[MOTOR_1] == -g_motor_target[MOTOR_2]);
    int32_t speed = g_motor_target[MOTOR_1];
    if (speed < 0) speed = -speed;
    assert(speed <= HEADING_TURN_WHEEL_LIMIT_MMPS * CHASSIS_MILLI_PER_MMPS_X100 / 100);
    if (i == 1)
    {
      assert(direction * g_motor_target[MOTOR_1] < 0);
    }
  }
  assert(status().error_01deg == 0);
  float final_yaw = wrap_deg(170.0f + (float)(direction * degrees));
  for (unsigned i = 0U; i <= HEADING_TURN_SETTLE_MS / HEADING_PERIOD_MS; ++i)
  {
    step_5ms(final_yaw, 0.0f);
  }
  assert(status().state == HEADING_HOLD_DONE);
  assert(status().error_01deg == 0 && status().dv_mmps == 0);
  assert(g_motor_target[MOTOR_1] == 0 && g_motor_target[MOTOR_2] == 0);
  step_5ms(final_yaw, 0.0f);
  assert(g_stop_all_calls == 2U); /* 启动清除旧目标，完成时停止。 */
}

static void test_turn_failure_and_transitions(void)
{
  reset_env();
  assert(!HeadingHold_StartTurn(0));
  assert(!HeadingHold_StartTurn(HEADING_TURN_MAX_DEG + 1));
  assert(!HeadingHold_StartTurn(-HEADING_TURN_MAX_DEG - 1));
  g_att.calibrated = false;
  assert(!HeadingHold_StartTurn(360));
  g_att.calibrated = true;
  assert(HeadingHold_StartTurn(360));
  g_att.heading_continuous = false;
  step_5ms(0.0f, 0.0f);
  assert(status().state == HEADING_HOLD_FAULT);
  assert(g_motor_target[0] == 0 && g_motor_target[1] == 0);

  reset_env();
  g_tick = UINT32_MAX - 100U;
  g_att.timestamp_ms = g_tick;
  assert(HeadingHold_StartTurn(360));
  g_tick += HEADING_TURN_TIMEOUT_BASE_MS + 360U * HEADING_TURN_TIMEOUT_PER_DEG_MS;
  HeadingHold_Task();
  assert(status().state == HEADING_HOLD_TIMEOUT);
  assert(g_motor_target[0] == 0 && g_motor_target[1] == 0);

  reset_env();
  assert(HeadingHold_StartTurn(1));
  step_5ms(2.0f, 0.0f); /* 越过目标后必须反向修正。 */
  assert(status().error_01deg == -10 && status().dv_mmps > 0);
  step_5ms(1.0f, 10.0f);
  for (unsigned i = 0U; i < 25U; ++i) step_5ms(1.0f, 10.0f);
  assert(status().state == HEADING_HOLD_RUNNING); /* 角度到位但转速未降下来。 */
  assert(HeadingHold_Start(600, 0));
  step_5ms(1.0f, 0.0f);
  assert(status().base_mmps == 600);
  assert(g_motor_target[0] > 0 && g_motor_target[1] > 0);
}

static void test_switch_relative_target_without_restart(void)
{
  reset_env();
  g_att.yaw_deg = 170.0f;
  assert(HeadingHold_Start(600, 20));
  step_5ms(-175.0f, 0.0f);
  int32_t left_before = g_motor_target[0], right_before = g_motor_target[1];
  int16_t dv_before = status().dv_mmps;
  assert(!HeadingHold_SetRelativeTarget(181));
  assert(HeadingHold_SetRelativeTarget(0));
  assert(status().error_01deg == -150); /* 原始170度减当前-175度，最短误差为-15度。 */
  assert(status().dv_mmps == dv_before);
  assert(g_motor_target[0] == left_before && g_motor_target[1] == right_before);
  assert(g_stop_all_calls == 0U);
  for (unsigned i = 0U; i < 5U; ++i) step_5ms(-175.0f, 0.0f);
  assert(status().dv_mmps > 0);
  assert(status().base_mmps == 450); /* 600基准，保留原有大误差降速。 */
  assert(HeadingHold_StartTurn(360));
  assert(!HeadingHold_SetRelativeTarget(0));
}

static void test_absolute_target_preserves_control_phase(void)
{
  reset_env();
  g_att.yaw_deg = 170.0f;
  assert(HeadingHold_Start(600, 0));
  g_tick += 4U;
  g_att.timestamp_ms = g_tick;
  int32_t left = g_motor_target[0], right = g_motor_target[1];
  assert(!HeadingHold_SetAbsoluteTarget(180001));
  assert(HeadingHold_SetAbsoluteTarget(-170000));
  assert(status().error_01deg == 200);
  assert(g_motor_target[0] == left && g_motor_target[1] == right && g_stop_all_calls == 0U);
  ++g_tick;
  g_att.timestamp_ms = g_tick;
  HeadingHold_Task(); /* 原来的第5ms就执行，没有从切目标时重新等待5ms。 */
  assert(g_motor_target[0] < g_motor_target[1]);
  assert(HeadingHold_StartTurn(360));
  assert(!HeadingHold_SetAbsoluteTarget(0));
}

int main(void)
{
  test_uncalibrated_and_bounds();
  test_left_turn_and_slew_limit();
  test_wrap_around_180();
  test_heading_floor();
  test_rate_damping();
  test_attitude_fault();
  test_phase_lock_retry();
  test_relative_turn_and_wrap(1, 360);
  test_relative_turn_and_wrap(-1, 360);
  test_relative_turn_and_wrap(1, 1080);
  test_turn_failure_and_transitions();
  test_switch_relative_target_without_restart();
  test_absolute_target_preserves_control_phase();
  printf("heading_hold host tests passed\n");
  return 0;
}
