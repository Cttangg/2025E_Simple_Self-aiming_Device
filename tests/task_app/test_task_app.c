#include "task_app.h"
#include "task_app_config.h"
#include "questions.h"
#include "display.h"
#include "imu_attitude.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t now;
static bool calibrated, continuous, available, accepted;
static bool led, buzzer;
static uint8_t pressed_mask, selected, last_key;
static Display_State screen;
static unsigned starts[4], ticks[4], stops[4], motor_stops;

uint32_t HAL_GetTick(void) { return now; }
uint8_t Key_GetPressedMask(void) { return pressed_mask; }
bool ImuAttitude_GetLatest(ImuAttitude_Sample *out)
{
  memset(out, 0, sizeof(*out));
  out->calibrated = calibrated;
  out->heading_continuous = continuous;
  return available;
}
void Display_SetState(Display_State state) { screen = state; }
void Display_SetPath(Display_Path path) { (void)path; }
void Display_SetTask(uint8_t question) { selected = question; }
void Display_OnKeyPressed(Key_Id key) { last_key = (uint8_t)(key + 1U); }
void LED_Set(bool on) { led = on; }
void Buzzer_Set(bool on) { buzzer = on; }
void Chassis_Stop(void) { ++motor_stops; }
void AcTest_Release(void) {}
void LineTrack_Stop(void) {}
void HeadingHold_Stop(void) {}

#define QUESTION_STUB(n) \
  bool Question##n##_Start(void) { ++starts[(n)-1]; return accepted; } \
  void Question##n##_Task(void) { ++ticks[(n)-1]; } \
  void Question##n##_Stop(void) { ++stops[(n)-1]; }
QUESTION_STUB(1)
QUESTION_STUB(2)
QUESTION_STUB(3)
QUESTION_STUB(4)

static TaskApp_Status status(void)
{
  TaskApp_Status out;
  TaskApp_GetStatus(&out);
  return out;
}

static void event(Key_Id key, Key_EventType type)
{
  Key_Event e = {.key = (uint8_t)key, .type = (uint8_t)type, .timestamp_ms = now};
  TaskApp_OnKeyEvent(&e);
}

static void click(Key_Id key)
{
  event(key, KEY_EVENT_PRESSED);
  event(key, KEY_EVENT_RELEASED);
}

static void step(uint32_t ms)
{
  now += ms;
  TaskApp_Task();
}

static void reset(void)
{
  now = 0U;
  calibrated = continuous = available = accepted = true;
  pressed_mask = selected = last_key = 0U;
  memset(starts, 0, sizeof(starts));
  memset(ticks, 0, sizeof(ticks));
  memset(stops, 0, sizeof(stops));
  motor_stops = 0U;
  TaskApp_Init();
}

static void start_question(Key_Id key)
{
  click(key);
  click(key);
  step(TASK_APP_START_MS);
  assert(status().state == TASK_APP_RUNNING);
}

static void test_selection_start_and_hold(void)
{
  reset();
  assert(status().state == TASK_APP_IDLE && selected == 0U);
  event(KEY_ID_1, KEY_EVENT_PRESSED);
  assert(status().state == TASK_APP_READY && selected == 1U);
  event(KEY_ID_1, KEY_EVENT_PRESSED);
  step(500U);
  assert(status().state == TASK_APP_READY && starts[0] == 0U);
  event(KEY_ID_1, KEY_EVENT_RELEASED);
  click(KEY_ID_2);
  assert(status().state == TASK_APP_READY && selected == 2U && last_key == 2U);
  click(KEY_ID_2);
  assert(status().state == TASK_APP_STARTING && screen == DISPLAY_START);
  assert(led && buzzer && starts[1] == 0U);
  step(99U);
  assert(led && buzzer);
  step(1U);
  assert(!led && !buzzer);
  step(100U);
  assert(led && buzzer && starts[1] == 0U);
  step(99U);
  assert(starts[1] == 0U);
  step(1U);
  assert(status().state == TASK_APP_STARTING && starts[1] == 0U);
  assert(!led && !buzzer); /* 前300ms提示结束，但仍需停满1秒。 */
  step(TASK_APP_START_MS - 301U);
  assert(starts[1] == 0U);
  step(1U);
  assert(status().state == TASK_APP_RUNNING && starts[1] == 1U);
  assert(!led && !buzzer && screen == DISPLAY_RUN);
  step(1U);
  assert(ticks[1] == 1U && starts[0] == 0U);
}

static void test_node_and_complete(void)
{
  reset();
  start_question(KEY_ID_1);
  assert(status().elapsed_ms == 0U);
  unsigned before_stop = motor_stops;
  TaskApp_NodeReached();
  assert(led && buzzer);
  step(50U);
  assert(ticks[0] > 0U && motor_stops == before_stop);
  TaskApp_Complete();
  assert(status().state == TASK_APP_COMPLETING && screen == DISPLAY_DONE);
  assert(status().elapsed_ms == 50U);
  assert(motor_stops == before_stop + 1U && stops[0] == 1U);
  assert(led && buzzer);
  unsigned before_ticks = ticks[0];
  TaskApp_NodeReached();
  click(KEY_ID_4); /* 完成提示期间不改题号，不重新启动。 */
  assert(selected == 1U && last_key == 4U);
  step(999U);
  assert(led && buzzer && ticks[0] == before_ticks);
  step(1U);
  assert(!led && !buzzer && status().state == TASK_APP_READY);
  assert(screen == DISPLAY_READY && selected == 1U);
  assert(status().elapsed_ms == 50U);
  click(KEY_ID_2);
  assert(status().elapsed_ms == 0U);
}

static void test_cancel_and_takeover(void)
{
  reset();
  click(KEY_ID_3);
  click(KEY_ID_3);
  click(KEY_ID_1);
  assert(status().state == TASK_APP_CANCELLING && selected == 3U);
  step(300U);
  assert(status().state == TASK_APP_READY && starts[2] == 0U);
  click(KEY_ID_3);
  step(TASK_APP_START_MS);
  assert(starts[2] == 1U);
  unsigned before = motor_stops;
  click(KEY_ID_2);
  assert(motor_stops == before + 1U && stops[2] == 1U);
  assert(status().state == TASK_APP_CANCELLING && selected == 3U);
  step(150U);
  assert(status().state == TASK_APP_READY);
  click(KEY_ID_3);
  TaskApp_Release();
  step(500U);
  assert(starts[2] == 1U && status().state == TASK_APP_READY);
  click(KEY_ID_3);
  step(TASK_APP_START_MS);
  before = motor_stops;
  TaskApp_Release();
  assert(motor_stops == before); /* 串口新控制目标不会被Release清零。 */
  assert(stops[2] == 2U && status().state == TASK_APP_READY);
}

static void test_faults_and_unimplemented(void)
{
  reset();
  calibrated = false;
  click(KEY_ID_1);
  click(KEY_ID_1);
  assert(status().state == TASK_APP_FAULT && status().error == TASK_APP_ERROR_IMU);
  assert(starts[0] == 0U);
  step(100U);
  assert(!led && !buzzer);
  step(100U);
  assert(led && buzzer);
  step(300U);
  assert(!led && !buzzer && status().state == TASK_APP_FAULT);
  calibrated = true;
  click(KEY_ID_1); /* 故障后先重新选题。 */
  assert(status().state == TASK_APP_READY);
  click(KEY_ID_1);
  continuous = false;
  step(TASK_APP_START_MS);
  assert(status().error == TASK_APP_ERROR_IMU && starts[0] == 0U);

  reset();
  accepted = false;
  click(KEY_ID_4);
  click(KEY_ID_4);
  step(TASK_APP_START_MS);
  assert(status().state == TASK_APP_FAULT && screen == DISPLAY_FAULT);
  assert(status().error == TASK_APP_ERROR_START_REJECTED && starts[3] == 1U && stops[3] == 1U);
}

static void test_manual_and_wrap(void)
{
  reset();
  now = UINT32_MAX - 100U;
  click(KEY_ID_4);
  click(KEY_ID_4);
  step(TASK_APP_START_MS);
  assert(status().state == TASK_APP_RUNNING && starts[3] == 1U);
  TaskApp_Complete();
  TaskApp_Fault(); /* 故障覆盖完成提示，立即再次停机。 */
  step(500U);
  assert(status().state == TASK_APP_FAULT && !buzzer && !led);
  reset();
  click(KEY_ID_1);
  click(KEY_ID_1);
  TaskApp_ManualIndicators();
  step(TASK_APP_START_MS);
  assert(status().state == TASK_APP_READY && starts[0] == 0U);
  pressed_mask = 1U;
  TaskApp_Init();
  event(KEY_ID_1, KEY_EVENT_PRESSED);
  assert(status().question == 0U);
  event(KEY_ID_1, KEY_EVENT_RELEASED);
  click(KEY_ID_1);
  assert(status().question == 1U);
}

int main(void)
{
  test_selection_start_and_hold();
  test_node_and_complete();
  test_cancel_and_takeover();
  test_faults_and_unimplemented();
  test_manual_and_wrap();
  puts("Task entry, dispatch, nonblocking indication and ownership tests passed");
  return 0;
}
