#include "square_track.h"
#include "square_track_config.h"
#include "line_track.h"
#include "chassis_config.h"
#include "grayscale.h"
#include "motor.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t g_now;
static uint8_t g_gray_bits;
static int64_t g_counts[MOTOR_COUNT];
static int32_t g_target_milli[MOTOR_COUNT];
static bool g_motor_stopped;

uint32_t HAL_GetTick(void) { return g_now; }
uint8_t Grayscale_Read(void) { return g_gray_bits; }

Motor_Result Motor_SetSpeed(Motor_Id id, int32_t target_milli)
{
  if (id >= MOTOR_COUNT) { return MOTOR_ERR_PARAM; }
  g_target_milli[id] = target_milli;
  g_motor_stopped = false;
  return MOTOR_OK;
}

void Motor_StopAll(void)
{
  g_target_milli[MOTOR_1] = 0;
  g_target_milli[MOTOR_2] = 0;
  g_motor_stopped = true;
}

Motor_Result Motor_GetSpeedSample(Motor_Id id, Motor_SpeedSample *sample)
{
  if (id >= MOTOR_COUNT || sample == NULL) { return MOTOR_ERR_PARAM; }
  memset(sample, 0, sizeof(*sample));
  sample->total_counts = g_counts[id];
  sample->target_milli = g_target_milli[id];
  return MOTOR_OK;
}

static int64_t mm_to_counts(int32_t mm)
{
  return ((int64_t)mm * SQUARE_TRACK_COUNTS_PER_MM_X10 + 5) / 10;
}

static void step_ms(uint32_t ms, uint8_t bits, int32_t left_counts_per_ms, int32_t right_counts_per_ms)
{
  g_gray_bits = bits;
  for (uint32_t i = 0U; i < ms; ++i)
  {
    g_now += 1U;
    g_counts[MOTOR_1] += left_counts_per_ms;
    g_counts[MOTOR_2] += right_counts_per_ms;
    LineTrack_Tick1ms();
    SquareTrack_Task();
    LineTrack_Task();
  }
}

static SquareTrack_Status status(void)
{
  SquareTrack_Status s = {0};
  SquareTrack_GetStatus(&s);
  return s;
}

static void reset_env(void)
{
  SquareTrack_Stop();
  LineTrack_Stop();
  Motor_StopAll();
  g_now = 1000U;
  g_counts[MOTOR_1] = 0;
  g_counts[MOTOR_2] = 0;
  g_gray_bits = 0x18U; /* 中间两路在黑线上。 */
  assert(SquareTrack_SetTurnProfile(SQUARE_TRACK_TURN_OUTER_MMPS,
                                    SQUARE_TRACK_TURN_INNER_MMPS,
                                    SQUARE_TRACK_BLIND_DEG));
  assert(SquareTrack_SetTrigger(SQUARE_TRACK_TRIGGER_LEFT_BLACK,
                                SQUARE_TRACK_CAPTURE_MASK,
                                SQUARE_TRACK_EDGE_MIN_MM));
  /* 预热 3 拍表决。 */
  step_ms(5U, 0x18U, 0, 0);
}

/* 模拟完成一次左直角转弯：先转过盲区，再由 PIN1(0x02) 捕线切回。 */
static void drive_one_corner(uint8_t trigger_bits)
{
  step_ms(20U, trigger_bits, 70, 70);
  assert(status().state == SQUARE_TURN);

  /* 转角仍在盲区内时，即使 PIN1 亮也绝不能误退出。 */
  step_ms(100U, 0x02U, 15, 75);
  assert(status().state == SQUARE_TURN);
  assert(status().turn_01deg > 0 && status().turn_01deg < SQUARE_TRACK_BLIND_DEG * 10);

  /* 核对外轮高速、内轮不降到 0（>= 50 mm/s）。 */
  int32_t left_mmps = (g_target_milli[MOTOR_1] * 100) / CHASSIS_MILLI_PER_MMPS_X100;
  int32_t right_mmps = (g_target_milli[MOTOR_2] * 100) / CHASSIS_MILLI_PER_MMPS_X100;
  assert(left_mmps >= CHASSIS_TIGHT_WHEEL_MIN_MMPS && right_mmps > left_mmps);

  /* 继续转过盲区（> 45°）后保持全白，再给 PIN1(0x02) 捕线。 */
  step_ms(300U, 0x00U, 14, 74);
  assert(status().state == SQUARE_TURN && status().turn_01deg >= SQUARE_TRACK_BLIND_DEG * 10);
  step_ms(15U, 0x02U, 14, 74);
  assert(status().state == SQUARE_LINE || status().state == SQUARE_FINISH);
}

static void test_left_black_one_lap_and_self_calib(void)
{
  reset_env();
  assert(!SquareTrack_Start(6U, 260));
  assert(!SquareTrack_Start(1U, 100));
  assert(SquareTrack_Start(1U, 260));
  assert(SquareTrack_Active());
  /* 运行中拒绝在线改参。 */
  assert(!SquareTrack_SetTurnProfile(280, 60, 45));
  assert(!SquareTrack_SetTrigger(0U, 0x02U, 600));

  /* 首边未到 150 mm 前，左直角特征必须被门控屏蔽。 */
  g_counts[MOTOR_1] += mm_to_counts(100);
  g_counts[MOTOR_2] += mm_to_counts(100);
  step_ms(20U, 0x03U, 0, 0);
  assert(status().state == SQUARE_LINE && status().corner_cnt == 0U);

  /* 首边行驶至 300 mm 处触发第 1 个角（模拟 AB 中前部起跑）。 */
  g_counts[MOTOR_1] += mm_to_counts(200);
  g_counts[MOTOR_2] += mm_to_counts(200);
  drive_one_corner(0x03U);
  assert(status().corner_cnt == 1U && status().state == SQUARE_LINE);

  /* 第 2 条边在 500 mm（< 650 mm）时触发左黑必须被屏蔽。 */
  g_counts[MOTOR_1] += mm_to_counts(500);
  g_counts[MOTOR_2] += mm_to_counts(500);
  step_ms(20U, 0x03U, 0, 0);
  assert(status().state == SQUARE_LINE && status().corner_cnt == 1U);

  /* 第 2 条边满 900 mm 触发第 2 个角，触发自标定 finish_mm = 900 - 300 = 600 mm。 */
  g_counts[MOTOR_1] += mm_to_counts(400);
  g_counts[MOTOR_2] += mm_to_counts(400);
  drive_one_corner(0x03U);
  assert(status().corner_cnt == 2U);

  /* 第 3、4 个角。 */
  for (uint8_t c = 2U; c < 4U; ++c)
  {
    g_counts[MOTOR_1] += mm_to_counts(900);
    g_counts[MOTOR_2] += mm_to_counts(900);
    drive_one_corner(0x03U);
  }
  assert(status().corner_cnt == 4U && status().state == SQUARE_FINISH);

  /* 末段走 500 mm 尚未到达自标定约 600 mm，继续保持 SQUARE_FINISH。 */
  g_counts[MOTOR_1] += mm_to_counts(500);
  g_counts[MOTOR_2] += mm_to_counts(500);
  step_ms(10U, 0x18U, 0, 0);
  assert(status().state == SQUARE_FINISH);

  /* 再走 150 mm 触发缓减速停机并完成。 */
  g_counts[MOTOR_1] += mm_to_counts(150);
  g_counts[MOTOR_2] += mm_to_counts(150);
  step_ms(10U, 0x18U, 0, 0);
  assert(status().state == SQUARE_DECEL);
  step_ms(SQUARE_TRACK_DECEL_MS + 20U, 0x18U, 0, 0);
  assert(status().state == SQUARE_DONE && status().error == SQUARE_ERR_NONE);
  assert(g_motor_stopped);
}

static void test_two_laps_does_not_stop_at_corner_four(void)
{
  reset_env();
  assert(SquareTrack_Start(2U, 260));
  for (uint8_t c = 0U; c < 8U; ++c)
  {
    int32_t dist = c == 0U ? 300 : 800;
    g_counts[MOTOR_1] += mm_to_counts(dist);
    g_counts[MOTOR_2] += mm_to_counts(dist);
    drive_one_corner(0x03U);
    if (c < 7U)
    {
      assert(status().state == SQUARE_LINE);
    }
  }
  assert(status().corner_cnt == 8U && status().state == SQUARE_FINISH);
}

static void test_lost_mode_single_corner(void)
{
  reset_env();
  assert(SquareTrack_SetTrigger(SQUARE_TRACK_TRIGGER_LOST, 0x02U, 650));
  assert(SquareTrack_Start(0U, 260)); /* laps = 0 单弯模式。 */

  g_counts[MOTOR_1] += mm_to_counts(250);
  g_counts[MOTOR_2] += mm_to_counts(250);
  drive_one_corner(0x00U); /* 丢线全白触发左转。 */
  assert(status().corner_cnt == 1U && status().state == SQUARE_FINISH);

  g_counts[MOTOR_1] += mm_to_counts(SQUARE_TRACK_SINGLE_EXIT_MM + 10);
  g_counts[MOTOR_2] += mm_to_counts(SQUARE_TRACK_SINGLE_EXIT_MM + 10);
  step_ms(SQUARE_TRACK_DECEL_MS + 30U, 0x18U, 0, 0);
  assert(status().state == SQUARE_DONE && g_motor_stopped);
}

static void test_safety_guards(void)
{
  /* 1. 全黑拎起保护。 */
  reset_env();
  assert(SquareTrack_Start(1U, 260));
  step_ms(SQUARE_TRACK_LIFT_CONFIRM_MS + 15U, 0xFFU, 0, 0);
  assert(status().state == SQUARE_FAULT && status().error == SQUARE_ERR_LIFT && g_motor_stopped);

  /* 2. 过转保护（>= 125° 未捕线）。 */
  reset_env();
  assert(SquareTrack_Start(1U, 260));
  g_counts[MOTOR_1] += mm_to_counts(200);
  g_counts[MOTOR_2] += mm_to_counts(200);
  step_ms(15U, 0x03U, 70, 70);
  assert(status().state == SQUARE_TURN);
  step_ms(900U, 0x00U, 10, 75);
  assert(status().state == SQUARE_FAULT && status().error == SQUARE_ERR_OVER_TURN && g_motor_stopped);

  /* 3. 单弯超时保护。 */
  reset_env();
  assert(SquareTrack_Start(1U, 260));
  g_counts[MOTOR_1] += mm_to_counts(200);
  g_counts[MOTOR_2] += mm_to_counts(200);
  step_ms(15U, 0x03U, 70, 70);
  assert(status().state == SQUARE_TURN);
  step_ms(SQUARE_TRACK_TURN_TIMEOUT_MS + 20U, 0x00U, 0, 0);
  assert(status().state == SQUARE_FAULT && status().error == SQUARE_ERR_TURN_TIMEOUT && g_motor_stopped);

  /* 4. 取消停机。 */
  reset_env();
  assert(SquareTrack_Start(1U, 260));
  SquareTrack_Stop();
  assert(status().state == SQUARE_FAULT && status().error == SQUARE_ERR_CANCEL && g_motor_stopped);
}

int main(void)
{
  test_left_black_one_lap_and_self_calib();
  test_two_laps_does_not_stop_at_corner_four();
  test_lost_mode_single_corner();
  test_safety_guards();
  puts("PASS: square_track state machine, blind-zone capture, laps and guards");
  return 0;
}
