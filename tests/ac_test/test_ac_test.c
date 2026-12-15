#include "ac_test.h"
#include "ac_test_config.h"
#include "q2_probe_config.h"
#include "bd_test_config.h"
#include "chassis.h"
#include "heading_hold.h"
#include "line_track.h"
#include "imu_attitude.h"
#include "icm45686.h"
#include "motor.h"
#include "debug_serial.h"
#include "uart.h"
#include "key.h"
#include "indicator.h"
#include "display.h"
#include "task_app.h"
#include "questions.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t now;
static uint8_t gray;
static ImuAttitude_Sample attitude;
static int32_t targets[2];
static unsigned stops;
static const char *rx;
static char tx[4096];
static size_t tx_length;
static bool key_pending;
static bool uart_busy;
static unsigned key_forwarded;
static unsigned displayed_task;
static int32_t startup_acceleration = 2000;
static TaskApp_Status task_status;
const TrackTrace *Question_TraceAt(uint8_t w, uint8_t i)
{
  static const TrackTrace t = {244, 1, -35, -38, 221, -140, 460, 325, 595};
  return w < 2U && !i ? &t : NULL;
}
const RouteEvent *Question_LogAt(uint8_t index)
{
  static const RouteEvent event = {.phase=3, .board_ms=1000, .duration_ms=500,
    .yaw_01deg=1560, .rate_01dps=800, .error_01deg=9999, .dv_mmps=-60,
    .base_mmps=540, .last_black=4};
  return index < 24U ? &event : NULL;
}
static unsigned driver_calls;

uint32_t HAL_GetTick(void) { return now; }
uint8_t Grayscale_Read(void) { return gray; }
bool ImuAttitude_GetLatest(ImuAttitude_Sample *out)
{
  *out = attitude;
  return attitude.valid;
}
Motor_Result Motor_SetSpeed(Motor_Id id, int32_t value)
{
  if (value < -100000 || value > 100000) return MOTOR_ERR_PARAM;
  targets[id] = value;
  return MOTOR_OK;
}
void Motor_StopAll(void) { targets[0] = targets[1] = 0; ++stops; }
Motor_Result Motor_SetOutput(Motor_Id id, int16_t value)
{
  targets[id] = value;
  return MOTOR_OK;
}
Motor_Result Motor_SetSpeedGains(Motor_Id id, int32_t p, int32_t i)
{
  ++driver_calls;
  (void)id; (void)p; (void)i;
  return MOTOR_OK;
}
Motor_Result Motor_SetStartupAcceleration(int32_t value)
{
  if (value < 100 || value > 20000) return MOTOR_ERR_PARAM;
  startup_acceleration = value;
  return MOTOR_OK;
}
Motor_Result Motor_GetSpeedSample(Motor_Id id, Motor_SpeedSample *out)
{
  memset(out, 0, sizeof(*out));
  out->target_milli = targets[id];
  out->reference_milli = targets[id];
  return MOTOR_OK;
}
int16_t Motor_GetOutput(Motor_Id id) { (void)id; return 0; }
int8_t Motor_GetDirection(Motor_Id id) { (void)id; return 1; }
bool Key_ReadEvent(Key_Event *out)
{
  if (!key_pending) return false;
  key_pending = false;
  out->key = KEY_ID_3;
  out->type = KEY_EVENT_PRESSED;
  return true;
}
void Display_OnKeyPressed(Key_Id key) { displayed_task = (unsigned)key + 1U; }
void TaskApp_OnKeyEvent(const Key_Event *event)
{
  ++key_forwarded;
  if (event->type == KEY_EVENT_PRESSED) { Display_OnKeyPressed((Key_Id)event->key); }
}
void TaskApp_Release(void) {}
static int32_t requested_laps;
bool TaskApp_StartQ4(int32_t laps) { requested_laps = laps; return true; }
void TaskApp_GetStatus(TaskApp_Status *out) { *out = task_status; }
void TaskApp_ManualIndicators(void) { ++driver_calls; }
void LED_Set(bool enabled) { (void)enabled; ++driver_calls; }
void Buzzer_Set(bool enabled) { (void)enabled; ++driver_calls; }
Icm45686_Result Icm45686_GetLatest(Icm45686_Sample *out)
{
  (void)out;
  return ICM45686_NO_DATA;
}
uint16_t UART_Read(UART_Port port, uint8_t *out, uint16_t capacity)
{
  (void)port;
  if (rx == NULL) return 0U;
  size_t count = strlen(rx);
  if (count > capacity) count = capacity;
  memcpy(out, rx, count);
  rx += count;
  return (uint16_t)count;
}
UART_Status UART_Send(UART_Port port, const uint8_t *data, uint16_t length, uint16_t *written)
{
  (void)port;
  if (uart_busy) { *written = 0U; return UART_ERR_BUSY; }
  assert(tx_length + length < sizeof(tx));
  memcpy(tx + tx_length, data, length);
  tx_length += length;
  tx[tx_length] = '\0';
  *written = length;
  return UART_OK;
}

static AcTest_Status status(void)
{
  AcTest_Status out;
  AcTest_GetStatus(&out);
  return out;
}
static void step(uint8_t bits)
{
  ++now;
  gray = bits;
  attitude.timestamp_ms = now;
  LineTrack_Tick1ms();
  AcTest_Task();
  LineTrack_Task();
  HeadingHold_Task();
}
static void reset(void)
{
  AcTest_Release();
  HeadingHold_Stop();
  LineTrack_Stop();
  memset(&attitude, 0, sizeof(attitude));
  attitude.valid = attitude.calibrated = attitude.heading_continuous = true;
  attitude.yaw_rate_valid = true;
  attitude.yaw_deg = 10.0f;
  for (unsigned i = 0U; i < 3U; ++i) step(0U);
  targets[0] = targets[1] = 0;
  stops = 0U;
  tx_length = 0U;
  key_pending = uart_busy = false;
  key_forwarded = 0U;
  memset(&task_status, 0, sizeof(task_status));
  driver_calls = 0U;
  rx = NULL;
  DebugSerial_Init();
}
static void command(const char *text)
{
  rx = text;
  do { DebugSerial_Task(); } while (*rx != '\0');
  rx = NULL;
}

static void test_start_and_capture(void)
{
  reset();
  attitude.calibrated = false;
  assert(!AcTest_Start(300, -39));
  assert(targets[0] == 0 && targets[1] == 0);
  attitude.calibrated = true;
  gray = 1U;
  assert(!AcTest_Start(300, -39));
  gray = 0U;
  assert(!AcTest_Start(199, -39));
  assert(AcTest_Start(300, -39));
  assert(!AcTest_Start(300, -39));
  assert(status().heading.error_01deg == -390);
  for (unsigned i = 0U; i < 5U; ++i) step(0U);
  assert(targets[0] > targets[1]); /* 右转：左轮快。 */
  attitude.yaw_deg = -29.0f; /* 相对初始10度右转39度。 */
  for (unsigned i = 0U; i < 5U; ++i) step(0U);
  assert(status().state == AC_TEST_RUNNING);
  step(0U); /* 状态快照读取上一拍航向结果。 */
  assert(status().heading.error_01deg == 0);
  step(1U);
  assert(status().state == AC_TEST_RUNNING); /* 单拍反光毛刺不停车。 */
  step(0U);
  step(0U);
  step(0x80U);
  step(0x80U);
  assert(status().state == AC_TEST_LINE_REACHED);
  assert(status().bitmap == 0x80U && stops == 1U);
  assert(targets[0] == 0 && targets[1] == 0);
  uint32_t frozen = status().elapsed_ms;
  for (unsigned i = 0U; i < 20U; ++i) step(0U);
  assert(status().elapsed_ms == frozen && targets[0] == 0 && targets[1] == 0);
}

static void test_timeout_fault_and_wrap(void)
{
  reset();
  now = UINT32_MAX - 100U;
  attitude.timestamp_ms = now;
  assert(AcTest_Start(300, -39));
  now += AC_TEST_TIMEOUT_MS;
  AcTest_Task();
  assert(status().state == AC_TEST_TIMEOUT && stops == 1U);
  assert(status().elapsed_ms == AC_TEST_TIMEOUT_MS);
  reset();
  assert(AcTest_Start(300, -39));
  attitude.heading_continuous = false;
  for (unsigned i = 0U; i < 6U; ++i) step(0U);
  assert(status().state == AC_TEST_FAULT);
  assert(targets[0] == 0 && targets[1] == 0);
}

static void test_serial_and_control_ownership(void)
{
  reset();
  command("ac\n");
  assert(status().state == AC_TEST_RUNNING);
  assert(status().heading.base_mmps == AC_TEST_CRUISE_MMPS);
  command("go 100\n");
  command("head 100\n");
  command("speed 1 100001\n");
  assert(status().state == AC_TEST_RUNNING);
  command("head 400 10\n");
  assert(status().state == AC_TEST_CANCELLED);
  step(0U);
  assert(targets[0] > 0 && targets[1] > 0);
  command("stop\n");
  command("ac 300 -39\n");
  assert(status().state == AC_TEST_RUNNING);
  command("scope 5\n");
  key_pending = true;
  DebugSerial_Task();
  assert(displayed_task == 3U);
  assert(strstr(tx, "key id=3 pressed\n") != NULL);
  for (unsigned i = 0U; i < 10U; ++i) step(0U);
  DebugSerial_Task();
  assert(strstr(tx, "fw:") != NULL);
  unsigned commas = 0U;
  for (const char *p = strstr(tx, "fw:"); *p != '\n'; ++p) commas += *p == ',';
  assert(commas == 6U); /* 固定7字段。 */
  command("stop\n");
  assert(status().state == AC_TEST_CANCELLED);
  for (unsigned i = 0U; i < 10U; ++i) step(0U);
  assert(targets[0] == 0 && targets[1] == 0);
  command("ac 300 -39\n");
  command("go 300\n");
  assert(status().state == AC_TEST_CANCELLED);
  command("stop\n");
  command("ac 300 -39\n");
  command("speed 1 5000\n");
  assert(status().state == AC_TEST_RUNNING);
  step(0U);
  assert(targets[0] != 5000);
  command("stop\n");
  command("ac 300 -39\n");
  command("motor 1 100\n");
  assert(status().state == AC_TEST_RUNNING);
  step(0U);
  assert(targets[0] != 100);
}

static void assert_driver_commands_rejected(void)
{
  int32_t left = targets[0], right = targets[1];
  int32_t acceleration = startup_acceleration;
  unsigned calls = driver_calls, previous_stops = stops;
  command("motor 1 100\n");
  command("speed 2 5000\n");
  command("pi 1 200 2000\n");
  command("accel 4000\n");
  command("led 1\n");
  command("buzzer 1\n");
  assert(targets[0] == left && targets[1] == right);
  assert(startup_acceleration == acceleration && driver_calls == calls);
  assert(stops == previous_stops);
}

static void test_driver_command_guard(void)
{
  static const uint8_t protected_states[] = {
    TASK_APP_STARTING, TASK_APP_RUNNING, TASK_APP_COMPLETING, TASK_APP_CANCELLING
  };
  reset();
  for (unsigned i = 0U; i < sizeof(protected_states); ++i)
  {
    task_status.state = protected_states[i];
    assert_driver_commands_rejected();
    assert(task_status.state == protected_states[i]);
    command("scope 5\n");
    command("stop\n");
    assert(stops == i + 1U); /* 停止命令仍然有效。 */
  }
  task_status.state = TASK_APP_READY;
  command("motor 1 100\n");
  command("speed 2 5000\n");
  command("pi 1 200 2000\n");
  command("led 1\n");
  command("buzzer 1\n");
  assert(targets[0] == 100 && targets[1] == 5000 && driver_calls == 5U);
  command("stop\n");
  command("head 300 0\n");
  assert_driver_commands_rejected();
  command("stop\n");
  command("go 300\n");
  assert_driver_commands_rejected();
  command("stop\n");
  command("speed 1 5000\n");
  assert(targets[0] == 5000); /* 释放上层后可再次调试。 */
}

static void test_heading_step(void)
{
  reset();
  command("scope 10\n");
  task_status.state = TASK_APP_RUNNING;
  command("hstep 600 72\n");
  task_status.state = TASK_APP_IDLE;
  command("hstep 601 72\n");
  command("hstep 600 91\n");
  command("hstep 600 0\n");
  assert(!HeadingStep_Active() && !targets[0] && !targets[1]);
  command("hstep 600 72\n");
  assert(HeadingStep_Active());
  command("head 400 0\n");
  command("hstep 600 -72\n");
  command("hstepcfg 40 350\n");
  for (unsigned i = 0; i < 799; ++i) { step(0xff); }
  const HeadingStep_Status *s = HeadingStep_StatusView();
  assert(s->state == 1 && s->target_01deg == 0 && s->base_mmps == 600);
  step(0xff);
  DebugSerial_Task();
  assert(strstr(tx, "fw:800,720,0,0,-20,350,330,0,370,0,2\n"));
  for (unsigned i = 0; i < 1999; ++i) { step(0); }
  assert(s->state == 2 && s->dv_mmps == -250);
  step(0);
  assert(s->state == 3 && s->elapsed_ms == 2800 && !targets[0] && !targets[1]);

  command("hstepcfg 40 350\n");
  command("hstepcfg 61 400\n");
  command("hsteppd 10000 200\n");
  command("hstep 600 -72\n");
  for (unsigned i = 0; i < 800; ++i) { step(0); }
  assert(s->target_01deg == -720 && s->dv_mmps == 40 && s->base_mmps == 350);
  for (unsigned i = 0; i < 50; ++i) { step(0); }
  assert(s->dv_mmps == 250);
  key_pending = true;
  DebugSerial_Task();
  assert(!key_forwarded && s->state == 4 && !targets[0] && !targets[1]);

  command("hstep 600 72\n");
  command("stop\n");
  assert(s->state == 4 && !targets[0] && !targets[1]);
  command("hstep 600 72\n");
  now += 31;
  HeadingHold_Task();
  assert(s->state == 5 && !targets[0] && !targets[1]);
  step(0);
  command("head 600 10\n");
  for (unsigned i = 0; i < 25; ++i) { step(0); }
  HeadingHold_Status h;
  HeadingHold_GetStatus(&h);
  assert(h.dv_mmps == -83 && h.base_mmps == 500);
  command("stop\n");
  command("hstepcfg 20 300\n");
  command("hsteppd 8000 200\n");
  command("hstep 600 72\n");
  for (unsigned i = 0; i < 870; ++i) { step(0); }
  assert(s->base_mmps == 300 && s->dv_mmps == -200);
  command("stop\n");
}

static void test_imu_command(void)
{
  HeadingHold_Status heading;
  reset();
  command("ac\n");
  command("imu 0\n");
  assert(status().state == AC_TEST_RUNNING);
  command("imu 360\n");
  assert(status().state == AC_TEST_CANCELLED);
  for (unsigned i = 0U; i < 5U; ++i) step(0U);
  HeadingHold_GetStatus(&heading);
  assert(heading.error_01deg == 3600 && heading.base_mmps == 0);
  assert(targets[0] < 0 && targets[1] > 0);
  command("stop\n");
  for (unsigned i = 0U; i < 5U; ++i) step(0U);
  assert(targets[0] == 0 && targets[1] == 0);
  command("imu -360\n");
  for (unsigned i = 0U; i < 5U; ++i) step(0U);
  HeadingHold_GetStatus(&heading);
  assert(heading.error_01deg == -3600 && heading.base_mmps == 0);
  assert(targets[0] > 0 && targets[1] < 0);
  command("stop\n");
}

static void test_startup_telemetry(void)
{
  reset();
  command("accel 4000\n");
  assert(startup_acceleration == 4000 && targets[0] == 0 && targets[1] == 0);
  command("accel -1\n");
  command("accel 0\n");
  command("accel 20001\n");
  assert(startup_acceleration == 4000);
  command("speed 1 10284\n");
  command("speed 2 10284\n");
  command("scope 6\n");
  for (unsigned i = 0U; i < 20U; ++i) step(0U);
  DebugSerial_Task();
  const char *line = strstr(tx, "fw:");
  assert(line != NULL);
  unsigned commas = 0U;
  for (const char *p = line; *p != '\n'; ++p) commas += *p == ',';
  assert(commas == 8U); /* 时间+两轮各四通道。 */
  assert(strstr(line, "0.000,10.284,10.284,0") != NULL);
  command("stop\n");
  command("accel 2000\n");
}

static void enter_correction(void)
{
  attitude.yaw_deg = -27.0f; /* 从出发10度进入AC相对-37度。 */
  for (unsigned i = 0U; i < 10U; ++i) step(0U);
  step(4U);
  step(4U);
  assert(status().state == AC_TEST_CORRECTING);
  assert(status().line_elapsed_ms > 0U);
  assert(status().heading.error_01deg == 370); /* 修正目标回到出发10度，而非IMU全局0。 */
  assert(stops == 0U && targets[0] > 0 && targets[1] > 0);
}

static void test_ac_correction(void)
{
  reset();
  command("acfix 600 -37 181\n");
  assert(targets[0] == 0 && targets[1] == 0);
  command("acfix 600 -37 0\n");
  assert(status().state == AC_TEST_RUNNING && status().heading.base_mmps == 600);
  enter_correction();
  for (unsigned i = 0U; i < 30U; ++i) step(4U);
  assert(status().state == AC_TEST_CORRECTING && targets[0] < targets[1]);
  assert(!AcTest_Start(600, -37));
  for (unsigned i = 0U; i < 3U; ++i) step(0U); /* 清除PIN2表决历史后再改变姿态。 */
  attitude.yaw_deg = 10.0f;
  attitude.yaw_rate_dps = 100.0f;
  for (unsigned i = 0U; i < 10U; ++i) step(0U);
  assert(status().state == AC_TEST_CORRECTING); /* 航向到位不再作为退出条件。 */
  step(4U);
  assert(status().state == AC_TEST_CORRECTING); /* 单拍接管探头毛刺不接管。 */
  step(0U);
  step(0U);
  step(4U);
  int32_t left = targets[0], right = targets[1], dv = Chassis_Dv();
  step(4U);
  assert(status().state == AC_TEST_TRACKING);
  assert(targets[0] == left && targets[1] == right && Chassis_Dv() == dv && stops == 0U);
  HeadingHold_Status heading;
  HeadingHold_GetStatus(&heading);
  assert(heading.state == HEADING_HOLD_IDLE);
  assert(!AcTest_Start(600, -37));
  attitude.heading_continuous = false; /* 接管后不再依赖IMU航向。 */
  for (unsigned i = 0U; i < 10U; ++i) step(4U);
  assert(status().state == AC_TEST_TRACKING && targets[0] > 0 && targets[1] > 0);
  LineTrack_Status line_status;
  LineTrack_GetStatus(&line_status);
  assert(line_status.state == LINE_TRACK_RUNNING && line_status.base_mmps == 540);
  uint32_t correction_ms = status().correction_elapsed_ms;
  step(0U);
  assert(status().state == AC_TEST_TRACKING); /* 表决仍见黑，不因原始单拍全白停车。 */
  step(0U);
  assert(status().state == AC_TEST_TRACK_COMPLETE);
  assert(status().correction_elapsed_ms == correction_ms);
  assert(targets[0] == 0 && targets[1] == 0 && stops == 1U);
  assert(status().line_elapsed_ms < status().elapsed_ms && status().correction_elapsed_ms > 0U);
  uint32_t frozen = status().elapsed_ms;
  for (unsigned i = 0U; i < 20U; ++i) step(0U);
  assert(status().elapsed_ms == frozen && stops == 1U);
  command("scope 7\n");
  tx_length = 0U;
  for (unsigned i = 0U; i < 10U; ++i) step(0U);
  DebugSerial_Task();
  const char *line = strstr(tx, "fw:");
  assert(line != NULL);
  unsigned commas = 0U;
  for (const char *p = line; *p != '\n'; ++p) commas += *p == ',';
  assert(commas == 9U); /* 修正遥测固定10通道。 */
}

static void test_correction_exits(void)
{
  reset();
  command("acfix 600 -37 0\n");
  enter_correction();
  attitude.yaw_deg = 3.0f; /* 沿正向修正30度，允许PIN1接管。 */
  for (unsigned i = 0U; i < 6U; ++i) step(0x18U);
  assert(status().state == AC_TEST_CORRECTING); /* PIN3+PIN4 不触发。 */
  step(2U);
  step(2U);
  assert(status().state == AC_TEST_TRACKING); /* PIN1单独见黑也能接管。 */
  command("stop\n");
  assert(status().state == AC_TEST_CANCELLED);
  LineTrack_Status line_status;
  LineTrack_GetStatus(&line_status);
  assert(line_status.state == LINE_TRACK_IDLE);
  assert(targets[0] == 0 && targets[1] == 0);
  reset();
  command("acfix 600 -37 0\n");
  enter_correction();
  attitude.heading_continuous = false;
  for (unsigned i = 0U; i < 6U; ++i) step(0U);
  assert(status().state == AC_TEST_FAULT && targets[0] == 0 && targets[1] == 0);
  reset();
  command("acfix 600 -37 0\n");
  enter_correction();
  now += AC_TEST_CORRECTION_TIMEOUT_MS;
  AcTest_Task();
  assert(status().state == AC_TEST_TIMEOUT && targets[0] == 0 && targets[1] == 0);
  reset();
  command("acfix 600 -37 0\n");
  enter_correction();
  command("stop\n");
  for (unsigned i = 0U; i < 10U; ++i) step(0U);
  assert(status().state == AC_TEST_CANCELLED && targets[0] == 0 && targets[1] == 0);
  reset();
  command("acfix\n");
  assert(status().heading.base_mmps == 600);
  assert(status().heading.error_01deg == -370); /* 默认AC目标统一为当前实测-37度。 */
  attitude.yaw_deg = -27.0f;
  for (unsigned i = 0U; i < 10U; ++i) step(0U);
  step(1U);
  step(1U);
  assert(status().state == AC_TEST_CORRECTING);
  assert(status().heading.error_01deg == 720); /* 默认修正目标为出发10度+35度。 */
  for (unsigned i = 0U; i < 80U; ++i) step(1U);
  assert(status().heading.base_mmps == 300 && Chassis_Dv() == -250);
  assert(targets[0] == 1714 && targets[1] == 18854); /* 50 / 550 mm/s */
  attitude.yaw_deg = 2.0f; /* 29度 */
  for (unsigned i = 0U; i < 10U; ++i) step(0x04U);
  assert(status().state == AC_TEST_CORRECTING);
  attitude.yaw_deg = 3.0f; /* 30度 */
  for (unsigned i = 0U; i < 10U; ++i) step(0x04U);
  assert(status().state == AC_TEST_TRACKING);
  command("stop\n");
  for (unsigned i = 0U; i < 3U; ++i) step(0U); /* 重新摆车后灰度全白。 */
  command("acfix\n");
  assert(status().state == AC_TEST_RUNNING);
  for (unsigned i = 0U; i < 80U; ++i) step(0U);
  assert(status().heading.base_mmps == 350 && Chassis_Dv() == 250);
  command("stop\n");
}

static void test_key_forwarding_with_uart_backpressure(void)
{
  reset();
  uart_busy = true;
  now += 50U;
  DebugSerial_Task(); /* 先产生一个无法发送完的遥测帧。 */
  key_pending = true;
  DebugSerial_Task();
  assert(key_forwarded == 1U && tx_length == 0U); /* 控制转发不等待串口。 */
  uart_busy = false;
  DebugSerial_Task();
  DebugSerial_Task();
  assert(strstr(tx, "key id=3 pressed") != NULL);
}

static void test_ac_entry_pins(void)
{
  for (unsigned pin = 0U; pin < 8U; ++pin)
  {
    reset();
    command("acfix 600 -37 20\n");
    attitude.yaw_deg = -27.0f;
    for (unsigned i = 0U; i < 10U; ++i) step(0U);
    for (unsigned i = 0U; i < 10U; ++i) step((uint8_t)(1U << pin));
    assert(status().state == AC_TEST_CORRECTING); /* 门槛前即使中间探头见黑也不接管。 */
    attitude.yaw_deg = 3.0f;
    for (unsigned i = 0U; i < 6U; ++i) step((uint8_t)(1U << pin));
    assert(status().state == (pin == 1U || pin == 2U ? AC_TEST_TRACKING : AC_TEST_CORRECTING));
    assert(stops == 0U);
  }
}

static void test_entry_angle_gate(void)
{
  /* 初次触线就在接管区，保持接管探头持续见黑；无需先全白或先释放接管探头。 */
  const struct { float start, wrong, before, boundary; int32_t target; } cases[] =
  {
    {170.0f, 150.0f, -171.0f, -170.0f, 60},
    {-170.0f, -150.0f, 171.0f, 170.0f, -60},
    {0.0f, -20.0f, 19.0f, 20.0f, 170},
    {0.0f, 20.0f, -19.0f, -20.0f, -170}
  };
  for (unsigned n = 0U; n < sizeof(cases) / sizeof(cases[0]); ++n)
  {
    reset();
    command("acgate 20\n"); /* 保留旧门槛的跨界回归测试。 */
    attitude.yaw_deg = cases[n].start;
    assert(AcTest_StartWithCorrection(600, 0, cases[n].target));
    step(4U);
    step(4U);
    for (unsigned i = 0U; i < 10U; ++i) step(4U);
    assert(status().state == AC_TEST_CORRECTING); /* 尚未转动，不得跳过修正。 */
    attitude.yaw_deg = cases[n].wrong;
    for (unsigned i = 0U; i < 10U; ++i) step(4U);
    assert(status().state == AC_TEST_CORRECTING); /* 反方向20度不算进度。 */
    attitude.yaw_deg = cases[n].before;
    for (unsigned i = 0U; i < 10U; ++i) step(4U);
    assert(status().state == AC_TEST_CORRECTING); /* 正方向19度未达到门槛。 */
    attitude.yaw_deg = cases[n].boundary;
    for (unsigned i = 0U; i < 6U; ++i) step(4U);
    assert(status().state == AC_TEST_TRACKING && stops == 0U);
  }

  reset();
  command("acgate 30\n");
  command("acgate -1\n");
  command("acgate 91\n");
  command("acfix 600 -37 0\n");
  enter_correction();
  attitude.yaw_deg = -2.0f; /* 已转25度，但门槛为30度。 */
  for (unsigned i = 0U; i < 10U; ++i) step(4U);
  assert(status().state == AC_TEST_CORRECTING);
  command("acgate 0\n"); /* 运动中拒绝修改。 */
  for (unsigned i = 0U; i < 10U; ++i) step(4U);
  assert(status().state == AC_TEST_CORRECTING);
  attitude.yaw_deg = 3.0f;
  for (unsigned i = 0U; i < 6U; ++i) step(4U);
  assert(status().state == AC_TEST_TRACKING);

  reset();
  command("acgate 0\n"); /* 显式关闭门槛，用于对照旧版行为。 */
  command("acfix 600 -37 0\n");
  step(2U);
  step(2U);
  step(2U);
  assert(status().state == AC_TEST_TRACKING);
}

static void test_q2_direct_probe(void)
{
  reset();
  command("acgate 90\n"); /* Q3门槛不能影响相切入弧测试。 */
  command("q2test\n");
  assert(status().state == AC_TEST_RUNNING && status().heading.error_01deg == 0);
  assert(targets[0] == 20568 && targets[1] == 20568);
  step(1U);
  assert(status().state == AC_TEST_RUNNING); /* 仍使用灰度3拍多数表决。 */
  int32_t left = targets[0], right = targets[1], dv = Chassis_Dv();
  step(1U);
  assert(status().state == AC_TEST_TRACKING && status().correction_elapsed_ms == 0U);
  assert(targets[0] == left && targets[1] == right && Chassis_Dv() == dv && stops == 0U);
  attitude.yaw_deg = -160.0f; /* 初始10度，累计右转170度。 */
  attitude.yaw_rate_dps = -90.0f;
  for (unsigned i = 0U; i < 10U; ++i) step(8U);
  assert(status().probe_yaw_01deg == -1700);
  assert(status().probe_exit_error_01deg == -100 && status().probe_rate_01dps == -900);
  step(8U); /* AcTest在LineTrack之前执行，下一轮读取已完成控制拍的快照。 */
  assert(status().probe_line.base_mmps == 580);
  attitude.yaw_deg = 179.0f; /* 继续顺时针越过-180，累计右转191度。 */
  step(8U);
  assert(status().probe_yaw_01deg == -1910 && status().probe_exit_error_01deg == 110);
  step(0U);
  assert(status().state == AC_TEST_TRACKING);
  step(0U);
  assert(status().state == AC_TEST_TRACK_COMPLETE && targets[0] == 0 && targets[1] == 0);
  assert(stops == 1U && status().probe_arc_ms > 0U);
  uint32_t end = status().elapsed_ms;
  attitude.yaw_deg = 100.0f;
  for (unsigned i = 0U; i < 20U; ++i) step(0U);
  assert(status().elapsed_ms == end && status().probe_yaw_01deg == -1910);
  command("scope 8\n");
  tx_length = 0U;
  for (unsigned i = 0U; i < 10U; ++i) step(0U);
  DebugSerial_Task();
  const char *line = strstr(tx, "fw:");
  assert(line != NULL);
  unsigned commas = 0U;
  for (const char *p = line; *p != '\n'; ++p) commas += *p == ',';
  assert(commas == 11U); /* 板上时间及11个观测字段。 */
}

static void test_q2_probe_exits(void)
{
  reset();
  gray = 1U;
  command("q2test\n");
  assert(targets[0] == 0 && targets[1] == 0);
  reset();
  command("q2test\n");
  now += Q2_PROBE_STRAIGHT_TIMEOUT_MS;
  AcTest_Task();
  assert(status().state == AC_TEST_TIMEOUT && targets[0] == 0 && targets[1] == 0);
  reset();
  command("q2test\n");
  step(1U);
  step(1U);
  now += Q2_PROBE_ARC_TIMEOUT_MS;
  AcTest_Task();
  assert(status().state == AC_TEST_TIMEOUT && targets[0] == 0 && targets[1] == 0);
  reset();
  command("q2test\n");
  step(1U);
  step(1U);
  attitude.heading_continuous = false;
  AcTest_Task();
  assert(status().state == AC_TEST_FAULT && targets[0] == 0 && targets[1] == 0);
  reset();
  command("q2test\n");
  command("stop\n");
  assert(status().state == AC_TEST_CANCELLED && targets[0] == 0 && targets[1] == 0);
}

static void enter_bd(const char *cmd, float origin)
{
  reset();
  attitude.yaw_deg = origin;
  command(cmd);
  assert(status().state == AC_TEST_CB_APPROACH);
  assert(!AcTest_SetEntryTurnAngle(0));
  assert_driver_commands_rejected();
  step(0U);
  assert(status().state == AC_TEST_CB_APPROACH);
  step(0x10U);
  step(0x10U);
  assert(status().state == AC_TEST_CB_TRACKING);
  attitude.yaw_deg = origin + 156.0f;
  if (attitude.yaw_deg >= 180.0f) { attitude.yaw_deg -= 360.0f; }
  attitude.yaw_rate_dps = 80.0f;
  for (unsigned i = 0U; i < 6U; ++i) step(0x10U);
  step(0U);
  int32_t left = targets[0], right = targets[1], dv = Chassis_Dv();
  step(0U);
  assert(status().state == AC_TEST_RUNNING && stops == 0U);
  assert(targets[0] == left && targets[1] == right && Chassis_Dv() == dv);
  assert(status().heading.error_01deg == (strcmp(cmd, "bdfix\n") == 0 ? 620 : 610));
}

static void test_bd_plain_and_mirror_correction(void)
{
  enter_bd("bdtest\n", 10.0f);
  for (unsigned i = 0U; i < 20U; ++i) step(0U);
  assert(targets[0] < targets[1]);
  step(1U);
  step(1U);
  assert(status().state == AC_TEST_LINE_REACHED && stops == 1U);
  assert(targets[0] == 0 && targets[1] == 0);

  enter_bd("bdfix\n", 170.0f); /* 目标170-142=28度，出弧不重新置零。 */
  attitude.yaw_deg = 28.0f;
  attitude.yaw_rate_dps = 0.0f;
  for (unsigned i = 0U; i < 20U; ++i) step(0x04U);
  assert(status().state == AC_TEST_RUNNING);
  for (unsigned i = 0U; i < 500U; ++i) step(0U);
  step(0x04U);
  step(0x04U);
  assert(status().state == AC_TEST_CORRECTING);
  assert(status().heading.error_01deg == -830); /* 修正目标wrap(170+135)=-55度。 */
  assert(status().line_elapsed_ms > 0U && stops == 0U);
  for (unsigned i = 0U; i < 80U; ++i) step(0x04U);
  assert(status().heading.base_mmps == 300 && Chassis_Dv() == 250);
  assert(targets[0] == 18854 && targets[1] == 1714);
  attitude.yaw_deg = -2.0f; /* 向右转30度，PIN2不允许接管。 */
  for (unsigned i = 0U; i < 7U; ++i) step(0x04U);
  assert(status().state == AC_TEST_CORRECTING);
  for (unsigned i = 0U; i < 7U; ++i) step(0x40U);
  assert(status().state == AC_TEST_TRACKING && stops == 0U);
  for (unsigned i = 0U; i < 6U; ++i) step(0x04U);
  step(0U);
  step(0U);
  assert(status().state == AC_TEST_TRACK_COMPLETE && targets[0] == 0 && targets[1] == 0);
}

static void test_second_ac(void)
{
  reset();
  command("ac2fix 600 181 -135\n");
  assert(!targets[0] && !targets[1]);
  attitude.yaw_deg = -170.0f;
  command("ac2fix\n");
  assert(status().state == AC_TEST_CB_APPROACH);
  step(4U);
  step(4U);
  assert(status().state == AC_TEST_CB_TRACKING);
  attitude.yaw_deg = 34.0f; /* DA右转156度。 */
  for (unsigned i = 0; i < 8; ++i) step(4U);
  step(0U);
  step(0U);
  assert(status().state == AC_TEST_RUNNING && status().heading.error_01deg == -620);
  attitude.yaw_deg = -28.0f;
  for (unsigned i = 0; i < 510; ++i) step(0U);
  for (unsigned i = 0; i < 85; ++i) step(0x40U);
  assert(status().state == AC_TEST_CORRECTING && status().heading.error_01deg == 830);
  assert(status().heading.base_mmps == 300 && Chassis_Dv() == -250);
  attitude.yaw_deg = 2.0f;
  for (unsigned i = 0; i < 8; ++i) step(0x40U);
  assert(status().state == AC_TEST_CORRECTING);
  for (unsigned i = 0; i < 8; ++i) step(0x02U);
  assert(status().state == AC_TEST_TRACKING);
  step(0U);
  step(0U);
  assert(status().state == AC_TEST_TRACK_COMPLETE && !targets[0] && !targets[1]);
}

static void test_bd_parameters_and_protection(void)
{
  reset();
  command("bdtest 600 -181\n");
  command("bdfix 600 -143 181\n");
  command("bdtest 600 -143 160\n");
  assert(targets[0] == 0 && targets[1] == 0);
  command("bdtest\n");
  now += BD_TEST_ENTRY_TIMEOUT_MS;
  attitude.timestamp_ms = now;
  AcTest_Task();
  assert(status().state == AC_TEST_TIMEOUT && stops == 1U);
  reset();
  command("bdfix\n");
  step(0x04U);
  step(0x04U);
  now += BD_TEST_ARC_TIMEOUT_MS;
  attitude.timestamp_ms = now;
  AcTest_Task();
  assert(status().state == AC_TEST_TIMEOUT && targets[0] == 0 && targets[1] == 0);
  enter_bd("bdtest 600 -143\n", 10.0f);
  now += BD_TEST_STRAIGHT_TIMEOUT_MS;
  attitude.timestamp_ms = now;
  AcTest_Task();
  assert(status().state == AC_TEST_TIMEOUT && targets[0] == 0 && targets[1] == 0);
  reset();
  command("bdfix\n");
  command("stop\n");
  assert(status().state == AC_TEST_CANCELLED && targets[0] == 0 && targets[1] == 0);
  reset();
  command("bdfix\n");
  step(0x04U);
  step(0x04U);
  attitude.heading_continuous = false;
  step(0x04U);
  assert(status().state == AC_TEST_FAULT && targets[0] == 0 && targets[1] == 0);

  /* 可调BD目标与D点修正角，始终相对C点启动方向。 */
  reset();
  command("bdfix 600 -140 155\n");
  step(0x04U);
  step(0x04U);
  attitude.yaw_deg = 166.0f;
  for (unsigned i = 0U; i < 6U; ++i) step(0x04U);
  step(0U);
  step(0U);
  assert(status().heading.error_01deg == 640);
  attitude.yaw_deg = -130.0f;
  for (unsigned i = 0U; i < 510U; ++i) step(0U);
  step(0x04U);
  step(0x04U);
  assert(status().state == AC_TEST_CORRECTING && status().heading.error_01deg == -650);
  command("stop\n");
  assert(status().state == AC_TEST_CANCELLED);
}

static void test_bd_right_pins(void)
{
  for (unsigned pin = 5U; pin <= 6U; ++pin)
  {
    enter_bd("bdfix 600 -143 160\n", 10.0f);
    attitude.yaw_deg = -133.0f;
    attitude.yaw_rate_dps = 0.0f;
    for (unsigned i = 0U; i < 510U; ++i) step(0U);
    step(0x80U);
    step(0x80U);
    assert(status().state == AC_TEST_CORRECTING);
    attitude.yaw_deg = -128.0f; /* 反向左转不满足镜像右转门槛。 */
    for (unsigned i = 0U; i < 7U; ++i) step((uint8_t)(1U << pin));
    assert(status().state == AC_TEST_CORRECTING);
    attitude.yaw_deg = -162.0f; /* 右转29度，中间位见黑仍不能接管。 */
    for (unsigned i = 0U; i < 7U; ++i) step((uint8_t)(1U << pin));
    assert(status().state == AC_TEST_CORRECTING);
    for (unsigned i = 0U; i < 3U; ++i) step(0x80U);
    attitude.yaw_deg = -163.0f; /* 右转30度，但侧边探头不能触发接管。 */
    for (unsigned i = 0U; i < 7U; ++i) step(0x80U);
    assert(status().state == AC_TEST_CORRECTING);
    step((uint8_t)(1U << pin));
    int32_t left = targets[0], right = targets[1], dv = Chassis_Dv();
    step((uint8_t)(1U << pin));
    assert(status().state == AC_TEST_TRACKING && stops == 0U);
    assert(targets[0] == left && targets[1] == right && Chassis_Dv() == dv);
    attitude.heading_continuous = false; /* 与acfix一致，接入灰度后不再依赖IMU。 */
    for (unsigned i = 0U; i < 20U; ++i) step((uint8_t)(1U << pin));
    assert(status().state == AC_TEST_TRACKING && targets[0] > 0 && targets[1] > 0);
    step(0U);
    step(0U);
    assert(status().state == AC_TEST_TRACK_COMPLETE && targets[0] == 0 && targets[1] == 0);
  }
}

static void test_gray_windows(void)
{
  reset();
  LineTrack_ResetLog();
  LineTrack_Status line;
  assert(LineTrack_Start(600));
  for (unsigned i = 0; i < 30; ++i) step(0x30);
  step(0);
  LineTrack_GetArcStatus(&line);
  assert(LineTrack_WindowCount() == 0);
  step(0);
  LineTrack_GetArcStatus(&line);
  LineTrack_Stop();
  assert(LineTrack_WindowCount() == 1 && !LineTrack_Window(0));
  step(0);
  for (unsigned i = 0; i < 25; ++i) step(0x30);
  /* 第二个窗口和第一个重叠，三个不同探头也可能表决出全白。 */
  assert(LineTrack_Start(600));
  step(4);
  step(8);
  step(16);
  LineTrack_GetArcStatus(&line);
  LineTrack_Stop();
  assert(LineTrack_WindowCount() == 2);
  for (unsigned i = 0; i < 80; ++i) step(16);
  assert(LineTrack_Window(0)[99].raw == 16);
  assert(LineTrack_Window(1)[20].raw == 16 && !LineTrack_Window(1)[20].voted);
  command("qgray\n");
  DebugSerial_Task();
  DebugSerial_Task();
  assert(strstr(tx, "fw:43,1,1,3,500,1560,3,3,00110000,00110000,1\n"));
  assert(strstr(tx, "fw:43,2,1,6,500,1560,0,1,00001000,00010000,0\n"));
  assert(strstr(tx, "fw:45,2\n"));
  tx_length = 0;
  command("qgray 1\n");
  for (unsigned i = 0; i < 100; ++i) DebugSerial_Task();
  assert(strstr(tx, "fw:44,1,-20,00110000,00110000\n"));
  assert(strstr(tx, "fw:44,1,0,00000000,00000000\n"));
  assert(strstr(tx, "fw:44,1,79,00010000,00010000\nfw:45,2\n"));
  LineTrack_ResetLog();
  assert(!LineTrack_Window(0));
}

int main(void)
{
  test_gray_windows();
  reset();
  command("qtrace 2\n");
  DebugSerial_Task();
  assert(strstr(tx, "fw:46,2,244,00000001,-35,-38,221,-140,460,325,595\nfw:47,1\n"));
  tx_length = 0U;
  command("qtrace\n");
  DebugSerial_Task();
  DebugSerial_Task();
  assert(strstr(tx, "fw:46,1,244,") && strstr(tx, "fw:46,2,244,") && strstr(tx, "fw:47,2\n"));
  tx_length = 0U;
  command("qtrace 8\n");
  assert(strstr(tx, "fw:47,0\n"));
  reset();
  uart_busy = true;
  command("qlog\n");
  assert(tx_length == 0U);
  uart_busy = false;
  for (unsigned i = 0; i < 26U; ++i) DebugSerial_Task();
  assert(strstr(tx, "fw:41,24,4,3,0,1000,500,1560,800,9999,-60,540,00000000,00000100\nfw:42,24\n"));
  tx_length = 0U;
  command("qlog\n");
  assert(strstr(tx, "fw:41,1,1,"));
  reset();
  command("q4 3\n");
  assert(requested_laps == 3);
  task_status.state = TASK_APP_RUNNING;
  task_status.target_laps = 3;
  task_status.completed_laps = 1;
  task_status.last_lap_ms = 9124;
  command("scope 9\n");
  now += 10U;
  DebugSerial_Task();
  assert(strstr(tx, ",3,3,1,9124,100,") != NULL);
  test_start_and_capture();
  test_timeout_fault_and_wrap();
  test_serial_and_control_ownership();
  test_driver_command_guard();
  test_imu_command();
  test_heading_step();
  test_startup_telemetry();
  test_ac_correction();
  test_correction_exits();
  test_ac_entry_pins();
  test_key_forwarding_with_uart_backpressure();
  test_bd_plain_and_mirror_correction();
  test_bd_parameters_and_protection();
  test_bd_right_pins();
  test_second_ac();
  /* 先验证AC和BD各自的上电门槛，再测试共享的acgate覆盖。 */
  test_entry_angle_gate();
  test_q2_direct_probe();
  test_q2_probe_exits();
  puts("AC capture and serial integration tests passed");
  return 0;
}
