#include "line_track.h"
#include "line_track_config.h"
#include "chassis_config.h"
#include "grayscale.h"
#include "motor.h"
#include "main.h"

#include <assert.h>
#include <stdio.h>

static uint32_t g_tick;
static uint8_t g_gray;
static int32_t g_motor_target[MOTOR_COUNT];
static uint32_t g_set_speed_calls[MOTOR_COUNT];
static uint32_t g_stop_all_calls;

uint32_t HAL_GetTick(void)
{
  return g_tick;
}

uint8_t Grayscale_Read(void)
{
  return g_gray;
}

Motor_Result Motor_SetSpeed(Motor_Id id, int32_t target_milli)
{
  assert(id < MOTOR_COUNT);
  g_motor_target[id] = target_milli;
  g_set_speed_calls[id]++;
  return MOTOR_OK;
}

void Motor_StopAll(void)
{
  g_stop_all_calls++;
}

static void step_1ms(uint8_t gray)
{
  g_gray = gray;
  g_tick++;
  LineTrack_Tick1ms();
  LineTrack_Task();
}

static void run_ms(uint32_t ms, uint8_t gray)
{
  for (uint32_t i = 0U; i < ms; i++)
  {
    step_1ms(gray);
  }
}

static void reset_env(void)
{
  LineTrack_Stop();
  assert(LineTrack_SetGains(LINE_TRACK_KP_MILLI, LINE_TRACK_KD_MS));
  g_tick = 100U;
  g_gray = 0x18U;
  /* 先在空闲态把 3 拍表决历史稳定到居中 0x18。 */
  run_ms(5U, 0x18U);
  g_motor_target[MOTOR_1] = 0;
  g_motor_target[MOTOR_2] = 0;
  g_set_speed_calls[MOTOR_1] = 0U;
  g_set_speed_calls[MOTOR_2] = 0U;
  g_stop_all_calls = 0U;
}

static void test_idle_refresh(void)
{
  LineTrack_Status st;
  reset_env();
  run_ms(5U, 0x80U);
  LineTrack_GetStatus(&st);
  assert(st.state == LINE_TRACK_IDLE);
  assert(st.bitmap == 0x80U);
  assert(st.error_01mm == 350);
  assert(st.dv_mmps == 0);
  assert(g_set_speed_calls[MOTOR_1] == 0U);
  assert(g_set_speed_calls[MOTOR_2] == 0U);
}

static void test_start_restart_and_bounds(void)
{
  reset_env();
  assert(!LineTrack_Start(199));
  assert(!LineTrack_Start(801));

  assert(LineTrack_Start(600));
  assert(g_motor_target[MOTOR_1] == 20568);
  assert(g_motor_target[MOTOR_2] == 20568);
  assert(g_set_speed_calls[MOTOR_1] == 1U);
  assert(g_set_speed_calls[MOTOR_2] == 1U);

  /* Stop 后再次 Start 必须重新下发电机目标。 */
  LineTrack_Stop();
  assert(LineTrack_Start(600));
  assert(g_set_speed_calls[MOTOR_1] == 2U);
  assert(g_set_speed_calls[MOTOR_2] == 2U);
}

static void test_unlimited_run(void)
{
  LineTrack_Status st;
  reset_env();
  assert(LineTrack_Start(600));
  run_ms(10000U, 0x18U);
  LineTrack_GetStatus(&st);
  assert(st.state == LINE_TRACK_RUNNING);
  assert(g_stop_all_calls == 0U);
}

static void test_glitch_filter_and_no_redundant_calls(void)
{
  LineTrack_Status st;
  reset_env();
  assert(LineTrack_Start(600));
  run_ms(10U, 0x18U);
  LineTrack_GetStatus(&st);
  assert(st.error_01mm == 0);
  assert(st.dv_mmps == 0);
  uint32_t calls_l = g_set_speed_calls[MOTOR_1];
  uint32_t calls_r = g_set_speed_calls[MOTOR_2];

  step_1ms(0x80U);
  run_ms(4U, 0x18U);
  LineTrack_GetStatus(&st);
  assert(st.error_01mm == 0);
  assert(st.dv_mmps == 0);
  assert(g_motor_target[MOTOR_1] == 20568);
  assert(g_motor_target[MOTOR_2] == 20568);
  assert(g_set_speed_calls[MOTOR_1] == calls_l);
  assert(g_set_speed_calls[MOTOR_2] == calls_r);
}

static void test_right_and_left_slew_limits(void)
{
  LineTrack_Status st;
  reset_env();
  assert(LineTrack_Start(600));

  int16_t prev_dv = 0;
  for (uint32_t k = 0U; k < 20U; k++)
  {
    run_ms(5U, 0x80U);
    LineTrack_GetStatus(&st);
    assert(st.error_01mm > 0);
    if (k > 0U)
    {
      assert(st.error_01mm == 350);
    }
    assert(st.dv_mmps - prev_dv <= CHASSIS_DV_STEP_MMPS);
    assert(st.dv_mmps >= prev_dv);
    int32_t lim = st.base_mmps - CHASSIS_WHEEL_MIN_MMPS;
    if (lim > CHASSIS_DV_MAX_MMPS)
    {
      lim = CHASSIS_DV_MAX_MMPS;
    }
    assert(st.dv_mmps <= lim);
    prev_dv = st.dv_mmps;
  }
  assert(st.dv_mmps > 0);
  assert(g_motor_target[MOTOR_1] > g_motor_target[MOTOR_2]);

  reset_env();
  assert(LineTrack_Start(600));
  run_ms(80U, 0x01U);
  LineTrack_GetStatus(&st);
  assert(st.error_01mm == -350);
  assert(st.dv_mmps < 0);
  assert(g_motor_target[MOTOR_2] > g_motor_target[MOTOR_1]);
}

static void test_center_and_split_cluster(void)
{
  LineTrack_Status st;
  reset_env();
  assert(LineTrack_Start(600));
  run_ms(10U, 0x18U);
  LineTrack_GetStatus(&st);
  assert(st.error_01mm == 0);

  run_ms(10U, 0x18U | 0x80U);
  LineTrack_GetStatus(&st);
  assert(st.error_01mm == 0);
}

static void test_lost_hold_and_timeout(void)
{
  LineTrack_Status st;
  reset_env();
  assert(LineTrack_Start(600));
  run_ms(15U, 0x80U);
  LineTrack_GetStatus(&st);
  assert(st.error_01mm == 350);

  run_ms(50U, 0x00U);
  LineTrack_GetStatus(&st);
  assert(st.state == LINE_TRACK_RUNNING);
  assert(st.error_01mm == LINE_TRACK_LOST_HOLD_01MM);

  run_ms(260U, 0x00U);
  LineTrack_GetStatus(&st);
  assert(st.state == LINE_TRACK_LOST);
  assert(g_stop_all_calls == 1U);
}

static void test_wide_timeout(void)
{
  LineTrack_Status st;
  reset_env();
  assert(LineTrack_Start(600));
  run_ms(50U, 0xFFU);
  LineTrack_GetStatus(&st);
  assert(st.state == LINE_TRACK_RUNNING);

  run_ms(60U, 0xFFU);
  LineTrack_GetStatus(&st);
  assert(st.state == LINE_TRACK_WIDE);
  assert(g_stop_all_calls == 1U);
}

static void test_entry_guard(void)
{
  LineTrack_Status st;
  reset_env();
  g_tick = UINT32_MAX - 100U;
  assert(LineTrack_Start(600));
  assert(LineTrack_TakeOver(600, 300, LINE_ENTRY_LEFT));
  run_ms(100U, 0x18U);
  LineTrack_GetStatus(&st);
  assert(st.dv_mmps == -40 && st.error_01mm == 0 && st.base_mmps == 600);
  run_ms(45U, 0x30U);
  LineTrack_GetStatus(&st);
  assert(st.dv_mmps == -40 && st.error_01mm == 100);
  run_ms(5U, 0x30U);
  LineTrack_GetStatus(&st);
  assert(st.dv_mmps == -40 + CHASSIS_DV_STEP_MMPS);
  run_ms(145U, 0x30U);
  LineTrack_GetStatus(&st);
  assert(st.dv_mmps == 0 && st.error_01mm == 100 && st.base_mmps == 560);
  run_ms(5U, 0x30U);
  LineTrack_GetStatus(&st);
  assert(st.dv_mmps == CHASSIS_DV_STEP_MMPS);

  assert(LineTrack_TakeOver(600, 300, LINE_ENTRY_RIGHT));
  run_ms(30U, 0x0CU);
  LineTrack_GetStatus(&st);
  assert(st.dv_mmps == 40 && st.error_01mm == -100);
  run_ms(30U, 0x60U);
  LineTrack_GetStatus(&st);
  assert(st.dv_mmps == 80);
  run_ms(110U, 0x0CU);
  LineTrack_GetStatus(&st);
  assert(st.dv_mmps == 0 && st.error_01mm == -100);
  assert(LineTrack_TakeOver(600, 300, LINE_ENTRY_FREE));
  run_ms(30U, 0x0CU);
  LineTrack_GetStatus(&st);
  assert(st.dv_mmps == -40);
  assert(LineTrack_TakeOver(600, 300, LINE_ENTRY_LEFT));
  assert(LineTrack_Start(600));
  run_ms(30U, 0x30U);
  LineTrack_GetStatus(&st);
  assert(st.dv_mmps == 40);
}

int main(void)
{
  test_entry_guard();
  test_idle_refresh();
  test_start_restart_and_bounds();
  test_unlimited_run();
  test_glitch_filter_and_no_redundant_calls();
  test_right_and_left_slew_limits();
  test_center_and_split_cluster();
  test_lost_hold_and_timeout();
  test_wide_timeout();
  printf("line_track host tests passed\n");
  return 0;
}
