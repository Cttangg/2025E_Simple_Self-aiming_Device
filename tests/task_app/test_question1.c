#include "task_app.h"
#include "task_app_config.h"
#include "questions_config.h"
#include "questions.h"
#include "heading_hold.h"
#include "line_track.h"
#include "display.h"
#include "imu_attitude.h"
#include "motor.h"
#include <assert.h>
#include <stdio.h>

static uint32_t now;
static uint8_t gray;
static float yaw;
static bool imu_valid, led, buzzer;
static int32_t targets[MOTOR_COUNT];
static unsigned speed_writes, motor_stops;
static Display_State screen;
static Display_Path path;

uint32_t HAL_GetTick(void) { return now; }
uint8_t Key_GetPressedMask(void) { return 0U; }
uint8_t Grayscale_Read(void) { return gray; }
bool ImuAttitude_GetLatest(ImuAttitude_Sample *out)
{
  *out = (ImuAttitude_Sample){.yaw_deg = yaw, .timestamp_ms = now,
    .valid = imu_valid, .calibrated = true, .heading_continuous = imu_valid, .yaw_rate_valid = true};
  return imu_valid;
}
Motor_Result Motor_GetSpeedSample(Motor_Id id, Motor_SpeedSample *out)
{
  *out = (Motor_SpeedSample){.speed_milli = id == MOTOR_1 ? 17140 : 20568};
  return MOTOR_OK;
}
Motor_Result Motor_SetSpeed(Motor_Id id, int32_t target)
{
  targets[id] = target;
  ++speed_writes;
  return MOTOR_OK;
}
void Motor_StopAll(void)
{
  targets[0] = targets[1] = 0;
  ++motor_stops;
}
void AcTest_Release(void) {}
void Display_SetState(Display_State state) { screen = state; }
void Display_SetPath(Display_Path value) { path = value; }
void Display_SetTask(uint8_t question) { (void)question; }
void Display_OnKeyPressed(Key_Id key) { (void)key; }
void LED_Set(bool on) { led = on; }
void Buzzer_Set(bool on) { buzzer = on; }

static TaskApp_Status status(void)
{
  TaskApp_Status s;
  TaskApp_GetStatus(&s);
  return s;
}

static void click(Key_Id key)
{
  Key_Event e = {.key = (uint8_t)key, .type = KEY_EVENT_PRESSED};
  TaskApp_OnKeyEvent(&e);
  e.type = KEY_EVENT_RELEASED;
  TaskApp_OnKeyEvent(&e);
}

static void step(uint32_t ms)
{
  now += ms;
  TaskApp_Task();
  HeadingHold_Task();
}

static void reset(void)
{
  TaskApp_Release();
  HeadingHold_Stop();
  now = 0U;
  gray = 0U;
  yaw = 81.0f;
  imu_valid = true;
  targets[0] = targets[1] = 0;
  speed_writes = motor_stops = 0U;
  TaskApp_Init();
}

static void start_q1(void)
{
  click(KEY_ID_1);
  click(KEY_ID_1);
  step(TASK_APP_START_MS);
  assert(status().state == TASK_APP_RUNNING && path == DISPLAY_PATH_AB);
}

static void test_wait_and_relative_zero(void)
{
  reset();
  click(KEY_ID_1);
  click(KEY_ID_1);
  step(999U);
  assert(status().state == TASK_APP_STARTING && targets[0] == 0 && targets[1] == 0);
  assert(speed_writes == 0U);
  yaw = -45.0f; /* 等待结束才建立起跑参考，并非按下按键时或IMU绝对0度。 */
  step(1U);
  assert(status().state == TASK_APP_RUNNING && screen == DISPLAY_RUN);
  assert(targets[0] == 20568 && targets[1] == 20568);
  step(5U);
  HeadingHold_Status heading;
  HeadingHold_GetStatus(&heading);
  assert(heading.error_01deg == 0);
  yaw = -40.0f;
  step(5U);
  HeadingHold_GetStatus(&heading);
  assert(heading.error_01deg == -50 && targets[0] > targets[1]);
}

static void test_any_black_stops_without_filter_delay(void)
{
  for (unsigned pin = 0U; pin < 8U; ++pin)
  {
    reset();
    start_q1();
    unsigned previous = motor_stops;
    gray = (uint8_t)(1U << pin);
    TaskApp_Task(); /* 同一毫秒、单次原始见黑，不等待表决或控制周期。 */
    assert(status().state == TASK_APP_COMPLETING && screen == DISPLAY_DONE);
    assert(targets[0] == 0 && targets[1] == 0 && motor_stops == previous + 1U);
    assert(led && buzzer);
    step(999U);
    assert(led && buzzer);
    step(1U);
    assert(status().state == TASK_APP_READY && !led && !buzzer);
  }
}

static void test_timeout_and_arrival_priority(void)
{
  reset();
  start_q1();
  step(QUESTION1_TIMEOUT_MS - 1U);
  assert(status().state == TASK_APP_RUNNING);
  step(1U);
  assert(status().state == TASK_APP_FAULT && status().error == TASK_APP_ERROR_TIMEOUT);
  assert(screen == DISPLAY_TIMEOUT && targets[0] == 0 && targets[1] == 0);
  reset();
  start_q1();
  gray = 1U;
  step(QUESTION1_TIMEOUT_MS);
  assert(status().state == TASK_APP_COMPLETING); /* 同拍见黑优先于超时。 */
  reset();
  now = UINT32_MAX - 200U;
  start_q1();
  step(QUESTION1_TIMEOUT_MS);
  assert(status().error == TASK_APP_ERROR_TIMEOUT);
}

static void test_initial_black_cancel_and_imu_failure(void)
{
  reset();
  click(KEY_ID_1);
  click(KEY_ID_1);
  gray = 1U;
  step(TASK_APP_START_MS);
  assert(status().state == TASK_APP_FAULT && speed_writes == 0U);
  reset();
  click(KEY_ID_1);
  click(KEY_ID_1);
  step(500U);
  click(KEY_ID_2);
  step(TASK_APP_START_MS);
  assert(status().state == TASK_APP_READY && speed_writes == 0U);
  reset();
  start_q1();
  imu_valid = false;
  step(5U); /* 航向控制器先发现IMU失效并停止。 */
  step(1U);
  assert(status().state == TASK_APP_FAULT && targets[0] == 0 && targets[1] == 0);
}

static void q2_step(uint32_t ms)
{
  while (ms--)
  {
    ++now;
    LineTrack_Tick1ms();
    TaskApp_Task();
    LineTrack_Task();
    Question_TraceTask();
    HeadingHold_Task();
  }
}

static void start_q2(void)
{
  gray = 0U;
  q2_step(3U); /* 清理表决历史。 */
  click(KEY_ID_2);
  click(KEY_ID_2);
  q2_step(TASK_APP_START_MS - 1U);
  assert(status().state == TASK_APP_STARTING && targets[0] == 0 && targets[1] == 0);
  q2_step(1U);
  assert(status().state == TASK_APP_RUNNING && path == DISPLAY_PATH_AB);
}

static void test_q2_full_route_and_absolute_heading(void)
{
  reset();
  start_q2();
  gray = 0x10U;
  q2_step(2U);
  assert(path == DISPLAY_PATH_BC && led && buzzer);
  yaw = 81.0f - 156.3f;
  q2_step(300U);
  gray = 0U;
  q2_step(1U);
  int32_t left = targets[0], right = targets[1];
  unsigned previous_stops = motor_stops, writes = speed_writes;
  q2_step(1U);
  assert(path == DISPLAY_PATH_CD && status().state == TASK_APP_RUNNING);
  assert(targets[0] == left && targets[1] == right && speed_writes == writes);
  assert(motor_stops == previous_stops); /* BC→CD交接不停车、不重置轮速目标。 */
  HeadingHold_Status heading;
  HeadingHold_GetStatus(&heading);
  assert(heading.error_01deg >= -238 && heading.error_01deg <= -236);
  q2_step(5U);
  assert(targets[0] > targets[1]); /* CD目标为-99度，继续右转消除剩余误差。 */
  yaw = -99.0f;
  q2_step(100U);
  gray = 0x08U;
  q2_step(2U);
  assert(path == DISPLAY_PATH_DA && status().state == TASK_APP_RUNNING);
  q2_step(300U);
  gray = 0U;
  q2_step(2U);
  assert(status().state == TASK_APP_COMPLETING && targets[0] == 0 && targets[1] == 0);
  assert(led && buzzer);
  q2_step(TASK_APP_COMPLETE_MS);
  assert(status().state == TASK_APP_READY && !led && !buzzer);
}

static void test_q2_timeouts_cancel_and_imu_fault(void)
{
  reset();
  yaw = -150.0f;
  start_q2();
  gray = 0x10U;
  q2_step(2U);
  yaw = 53.7f; /* 跨±180度右转156.3度，CD绝对目标应为+30度。 */
  q2_step(10U);
  gray = 0U;
  q2_step(2U);
  HeadingHold_Status heading;
  HeadingHold_GetStatus(&heading);
  assert(path == DISPLAY_PATH_CD && heading.error_01deg >= -238 && heading.error_01deg <= -236);
  reset();
  now = UINT32_MAX - 500U;
  start_q2();
  q2_step(QUESTION2_STRAIGHT_TIMEOUT_MS);
  assert(status().error == TASK_APP_ERROR_TIMEOUT && targets[0] == 0 && targets[1] == 0);
  reset();
  start_q2();
  gray = 0x10U;
  q2_step(2U);
  q2_step(QUESTION2_ARC_TIMEOUT_MS);
  assert(status().error == TASK_APP_ERROR_TIMEOUT && targets[0] == 0 && targets[1] == 0);
  reset();
  start_q2();
  gray = 0x10U;
  q2_step(2U);
  gray = 0U;
  imu_valid = false;
  q2_step(2U);
  assert(status().state == TASK_APP_FAULT && targets[0] == 0 && targets[1] == 0);
  reset();
  start_q2();
  click(KEY_ID_2);
  q2_step(500U);
  assert(status().state == TASK_APP_READY && targets[0] == 0 && targets[1] == 0);
}

static void start_q3(void)
{
  reset();
  q2_step(3U);
  click(KEY_ID_3);
  click(KEY_ID_3);
  q2_step(TASK_APP_START_MS - 1U);
  assert(status().state == TASK_APP_STARTING && targets[0] == 0 && targets[1] == 0);
  yaw = 170.0f;
  q2_step(1U);
  assert(status().state == TASK_APP_RUNNING && path == DISPLAY_PATH_AC);
}

static void test_q3_shared_origin(void)
{
  HeadingHold_Status h;
  LineTrack_Status line;
  start_q3();
  unsigned before = motor_stops;
  HeadingHold_GetStatus(&h);
  assert(h.error_01deg == -370);
  yaw = 133.0f;
  q2_step(497U);
  gray = 0x04U;
  q2_step(2U);
  assert(path == DISPLAY_PATH_AC);
  q2_step(1U);
  HeadingHold_GetStatus(&h);
  assert(path == DISPLAY_PATH_CB && led && buzzer && h.error_01deg == 820);
  q2_step(80U);
  HeadingHold_GetStatus(&h);
  assert(h.base_mmps == 300 && h.dv_mmps == -250);
  yaw = 162.0f; /* 已左转29度，PIN2仍不接管。 */
  q2_step(10U);
  LineTrack_GetStatus(&line);
  assert(line.state != LINE_TRACK_RUNNING);
  gray = 0x18U;
  q2_step(3U);
  yaw = 163.0f;
  q2_step(10U);
  LineTrack_GetStatus(&line);
  assert(line.state != LINE_TRACK_RUNNING);
  gray = 0x02U; /* 30度后 PIN1 可单独接管。 */
  q2_step(10U);
  LineTrack_GetStatus(&line);
  assert(line.state == LINE_TRACK_RUNNING);
  yaw = -34.0f; /* 相对A点+156度，BD目标+218度。 */
  q2_step(200U);
  gray = 0U;
  q2_step(1U);
  unsigned writes = speed_writes;
  q2_step(1U);
  HeadingHold_GetStatus(&h);
  assert(path == DISPLAY_PATH_BD && led && buzzer && h.error_01deg == 620);
  assert(speed_writes == writes && motor_stops == before);
  /* 回放出弧后第9、10 ms的短暂见黑，表决通过也不能触发D点修正。 */
  q2_step(8U);
  gray = 0x04U;
  q2_step(1U);
  gray = 0x7EU;
  q2_step(1U);
  LineTrack_GetStatus(&line);
  assert(line.bitmap == 0x04U && path == DISPLAY_PATH_BD);
  gray = 0U;
  yaw = 28.0f;
  q2_step(488U);
  assert(path == DISPLAY_PATH_BD);
  gray = 0x20U;
  q2_step(2U);
  HeadingHold_GetStatus(&h);
  assert(path == DISPLAY_PATH_DA && led && buzzer && h.error_01deg == -830);
  q2_step(80U);
  HeadingHold_GetStatus(&h);
  assert(h.base_mmps == 300 && h.dv_mmps == 250);
  yaw = -1.0f;
  q2_step(10U);
  LineTrack_GetStatus(&line);
  assert(line.state != LINE_TRACK_RUNNING);
  gray = 0x06U;
  q2_step(3U);
  yaw = -2.0f;
  q2_step(10U);
  LineTrack_GetStatus(&line);
  assert(line.state != LINE_TRACK_RUNNING);
  gray = 0x40U; /* 右转30度后 PIN6 接管。 */
  q2_step(10U);
  LineTrack_GetStatus(&line);
  assert(line.state == LINE_TRACK_RUNNING && motor_stops == before);
  gray = 0U;
  q2_step(2U);
  assert(status().state == TASK_APP_COMPLETING && led && buzzer);
  assert(targets[0] == 0 && targets[1] == 0);
  q2_step(TASK_APP_COMPLETE_MS);
  assert(status().state == TASK_APP_READY && !led && !buzzer);

  start_q3();
  gray = 1U;
  q2_step(QUESTION3_CAPTURE_GUARD_MS + QUESTION3_CORRECTION_TIMEOUT_MS);
  assert(status().error == TASK_APP_ERROR_TIMEOUT && targets[0] == 0 && targets[1] == 0);
}

static void run_q4_laps(unsigned count)
{
  q2_step(TASK_APP_START_MS);
  unsigned before = motor_stops;
  uint32_t run_start = now;
  for (unsigned lap = 1; lap <= count; ++lap)
  {
    uint32_t start = now;
    assert(status().target_laps == count && path == DISPLAY_PATH_AC);
    assert(!TaskApp_StartQ4(1));
    yaw = lap == 1U ? 44.0f : 43.0f; /* 起跑81度，首圈-37度，跨圈-38度。 */
    q2_step(QUESTION3_CAPTURE_GUARD_MS);
    gray = 4U;
    q2_step(2U);
    yaw += 30.0f;
    q2_step(20U);
    yaw = -123.0f;
    q2_step(200U);
    gray = 0U;
    q2_step(2U);
    assert(path == DISPLAY_PATH_BD);
    yaw = -61.0f;
    q2_step(QUESTION3_CAPTURE_GUARD_MS);
    gray = 32U;
    q2_step(2U);
    yaw = -91.0f;
    q2_step(20U);
    yaw = 106.0f;
    q2_step(350U);
    assert(!Question_TraceAt(0, 0));
    gray = 0U;
    q2_step(1U);
    unsigned writes = speed_writes;
    q2_step(1U);
    assert(status().completed_laps == lap && status().last_lap_ms == now - start);
    assert(status().elapsed_ms == now - run_start);
    if (lap < count)
    {
      HeadingHold_Status h;
      HeadingHold_GetStatus(&h);
      assert(status().state == TASK_APP_RUNNING && led && buzzer);
      assert(h.error_01deg == -630 && speed_writes == writes && motor_stops == before);
    }
  }
  assert(status().state == TASK_APP_COMPLETING && targets[0] == 0 && targets[1] == 0);
  q2_step(TASK_APP_COMPLETE_MS);
  assert(status().state == TASK_APP_READY && status().completed_laps == count);
  for (unsigned i = 0; i < count * 6U; ++i)
  {
    const RouteEvent *e = Question_LogAt(i);
    assert(e && e->phase == i % 6U + 1U);
    assert(e->reason == (i + 1U == count * 6U ? ROUTE_DONE : ROUTE_NEXT));
    if (i) { assert(e->board_ms - Question_LogAt(i - 1U)->board_ms == e->duration_ms); }
    if (e->phase == 1)
    {
      assert(e->bitmap == 4 && e->yaw_01deg == (i == 0U ? -370 : -380));
      assert(e->error_01deg == 0);
    }
    if (e->phase == 2) { assert(e->yaw_01deg + e->error_01deg == 450 && e->bitmap == 4U); }
    if (e->phase == 5) { assert(e->yaw_01deg + e->error_01deg == -2250 && e->bitmap == 32U); }
    if (e->phase == 3) { assert(e->bitmap == 0 && e->last_black == 4 && e->yaw_01deg == 1560); }
    if (e->phase == 6) { assert(e->bitmap == 0 && e->last_black == 32 && e->yaw_01deg == 250); }
  }
  assert(!Question_LogAt(count * 6U));
  for (unsigned w = 0; w < count * 2U; ++w)
  {
    const RouteEvent *exit_event = Question_LogAt(3U * w + 2U);
    unsigned end = w % 2U ? 300U : exit_event->duration_ms;
    unsigned last = (end + 4U) / 5U;
    for (unsigned i = 0; i <= last; ++i)
    {
      const TrackTrace *t = Question_TraceAt(w, i);
      assert(t && t->elapsed_ms == (i == last ? end : 5U * i));
      assert(t->left_mmps == 500 && t->right_mmps == 600);
      assert(t->bitmap == (w % 2U ? 32U : (i == last ? 0U : 4U)));
    }
    assert(!Question_TraceAt(w, last + 1U));
  }
  assert(!Question_TraceAt(count * 2U, 0));
  assert(LineTrack_WindowCount() == 2U * count);
  for (unsigned i = 0; i < count * 2U; ++i)
  {
    const volatile GraySample *s = LineTrack_Window(i);
    assert(s && s[18].raw == (i % 2U ? 32U : 4U));
    assert(s[19].raw == 0 && s[19].voted != 0);
    assert(s[20].voted == 0 && s[99].raw == 0);
  }
}

static void test_q4_independent_starts(void)
{
  reset();
  assert(!TaskApp_StartQ4(0) && !TaskApp_StartQ4(5));
  assert(TaskApp_StartQ4(2));
  assert(!TaskApp_StartQ4(2));
  run_q4_laps(2U);
  reset();
  click(KEY_ID_4);
  click(KEY_ID_4);
  run_q4_laps(4U);
  start_q3();
  assert(!Question_LogAt(0));
  q2_step(QUESTION3_STRAIGHT_TIMEOUT_MS);
  assert(Question_LogAt(0)->reason == ROUTE_TIMEOUT && !Question_LogAt(1));
  assert(!Question_TraceAt(0, 0));
  start_q3();
  click(KEY_ID_4);
  assert(Question_LogAt(0)->reason == ROUTE_CANCEL && !Question_LogAt(1));
}

int main(void)
{
  test_wait_and_relative_zero();
  test_any_black_stops_without_filter_delay();
  test_timeout_and_arrival_priority();
  test_initial_black_cancel_and_imu_failure();
  test_q2_full_route_and_absolute_heading();
  test_q2_timeouts_cancel_and_imu_fault();
  test_q3_shared_origin();
  test_q4_independent_starts();
  puts("Q1-Q4 integrated routes, lap counts, handoff and timeout tests passed");
  return 0;
}
