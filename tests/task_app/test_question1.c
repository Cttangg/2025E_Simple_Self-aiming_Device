#include "task_app.h"
#include "task_app_config.h"
#include "questions_config.h"
#include "heading_hold.h"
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
void LineTrack_Stop(void) {}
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

int main(void)
{
  test_wait_and_relative_zero();
  test_any_black_stops_without_filter_delay();
  test_timeout_and_arrival_priority();
  test_initial_black_cancel_and_imu_failure();
  puts("Q1 integrated heading, 1s wait, immediate capture and timeout tests passed");
  return 0;
}
