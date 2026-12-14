#include "debug_serial.h"
#include "main.h"
#include "motor.h"
#include "motor_config.h"
#include "motor_spin_test.h"
#ifdef MOTOR_SPIN_TEST
#include "motor_spin_test_config.h"
#endif
#include "uart.h"
#include "key.h"
#include "key_config.h"
#include "task_app.h"
#include "grayscale.h"
#include "chassis_config.h"
#include "line_track.h"
#include "heading_hold.h"
#include "ac_test.h"
#include "ac_test_config.h"
#include "q2_probe_config.h"
#include "bd_test_config.h"
#include "icm45686.h"
#include "indicator.h"
#include "display.h"
#include <string.h>

/* 编码器采样与 PI 在 motor 模块执行；这里仅处理命令和 20 Hz 遥测。 */
#define ENCODER_WINDOW_SAMPLES MOTOR_DISPLAY_WINDOW_TICKS
#define ENCODER_COUNTS_PER_PULSE 4U
static char g_tx[128], g_command[48];
static uint16_t g_length, g_sent;
static uint8_t g_command_length, g_discard;
/* 控制事件立即转发；串口提示独立暂存，背压不推迟按键启停。 */
static uint8_t g_key_log[KEY_EVENT_QUEUE_SIZE], g_key_head, g_key_tail, g_key_count;
static uint32_t g_last_send;
static uint8_t g_scope; /* 0综合；1/2电机5ms；3/4/5/7/8外环10ms；6双轮启动20ms。 */
#ifdef MOTOR_SPIN_TEST
static uint16_t g_spin_read_index;
static uint32_t g_spin_last_frame_ms;
static uint8_t g_spin_read_phase, g_spin_reply;
static int32_t g_spin_error;
#endif
static void append(char c) { g_tx[g_length++] = c; }
static void fw_prefix(void) { append('f'); append('w'); append(':'); }
static void binary_field(uint8_t bits)
{
  for (int bit = 7; bit >= 0; bit--)
  {
    append((char)('0' + ((bits >> bit) & 1U)));
  }
  append(',');
}
static void number(int32_t value)
{
  char digits[10];
  uint8_t n = 0U;
  uint32_t magnitude = value < 0 ? 0U - (uint32_t)value : (uint32_t)value;
  if (value < 0) { append('-'); }
  do { digits[n++] = (char)('0' + magnitude % 10U); magnitude /= 10U; } while (magnitude);
  while (n) { append(digits[--n]); }
}
static void field(int32_t value) { number(value); append(','); }
/* 20 ms 计数 / 40 次采样 / 四倍频，精确输出至 0.00625 脉冲/0.5 ms。 */
static void pulse_field(int32_t counts)
{
  const uint32_t divisor = ENCODER_WINDOW_SAMPLES * ENCODER_COUNTS_PER_PULSE;
  uint32_t magnitude = counts < 0 ? 0U - (uint32_t)counts : (uint32_t)counts;
  uint32_t fraction = (magnitude % divisor) * 100000U / divisor;
  if (counts < 0) { append('-'); }
  number((int32_t)(magnitude / divisor));
  append('.');
  for (uint32_t place = 10000U; place != 0U; place /= 10U)
  {
    append((char)('0' + fraction / place));
    fraction %= place;
  }
  append(',');
}
/* 仅解析十进制 int32，越界直接拒绝，不依赖 strtol/errno。 */
static bool read_integer(char **cursor, int32_t *out)
{
  char *p = *cursor;
  while (*p == ' ' || *p == '\t') { p++; }
  bool negative = *p == '-';
  if (*p == '-' || *p == '+') { p++; }
  if (*p < '0' || *p > '9') { return false; }
  uint32_t magnitude = 0U;
  uint32_t limit = negative ? 2147483648U : 2147483647U;
  do
  {
    uint32_t digit = (uint32_t)(*p++ - '0');
    if (magnitude > (limit - digit) / 10U) { return false; }
    magnitude = magnitude * 10U + digit;
  } while (*p >= '0' && *p <= '9');
  if (*p != '\0' && *p != ' ' && *p != '\t') { return false; }
  *out = magnitude == 2147483648U ? INT32_MIN :
      (negative ? -(int32_t)magnitude : (int32_t)magnitude);
  *cursor = p;
  return true;
}
/* 上层持有控制权时，底层调试不得改写电机、内环参数或声光提示。 */
static bool reject_driver_command(const char *cmd)
{
  if (strcmp(cmd, "motor") != 0 && strcmp(cmd, "speed") != 0 &&
      strcmp(cmd, "pi") != 0 && strcmp(cmd, "accel") != 0 &&
      strcmp(cmd, "led") != 0 && strcmp(cmd, "buzzer") != 0 &&
      strcmp(cmd, "spin_step") != 0 && strcmp(cmd, "wheel1_step") != 0 &&
      strcmp(cmd, "wheel2_step") != 0)
  {
    return false;
  }

  TaskApp_Status task;
  TaskApp_GetStatus(&task);
  if (task.state == TASK_APP_STARTING || task.state == TASK_APP_RUNNING ||
      task.state == TASK_APP_COMPLETING || task.state == TASK_APP_CANCELLING)
  {
    return true;
  }
  HeadingHold_Status heading;
  LineTrack_Status line;
  HeadingHold_GetStatus(&heading);
  LineTrack_GetStatus(&line);
  return heading.state == HEADING_HOLD_RUNNING || line.state == LINE_TRACK_RUNNING;
}
static void command(void)
{
  char *cmd = g_command;
  char *args;
  int32_t values[3];
  uint8_t count = 0U;

  while (*cmd == ' ' || *cmd == '\t')
  {
    cmd++;
  }
  if (*cmd == '\0')
  {
    return;
  }

  args = cmd;
  while (*args != '\0' && *args != ' ' && *args != '\t')
  {
    args++;
  }
  if (*args != '\0')
  {
    *args++ = '\0';
  }

  for (;;)
  {
    while (*args == ' ' || *args == '\t')
    {
      args++;
    }
    if (*args == '\0')
    {
      break;
    }
    if (count == 3U || !read_integer(&args, &values[count]))
    {
      return;
    }
    count++;
  }

  if (reject_driver_command(cmd))
  {
    return;
  }

  if ((count <= 2U && strcmp(cmd, "bdtest") == 0) ||
      (count <= 3U && strcmp(cmd, "bdfix") == 0))
  {
    if (AcTest_StartBDTest(count >= 1U ? values[0] : BD_TEST_CRUISE_MMPS,
        count >= 2U ? values[1] : BD_TEST_REL_DEG, strcmp(cmd, "bdfix") == 0,
        count == 3U ? values[2] : BD_TEST_CORRECTION_REL_DEG)) { TaskApp_Release(); }
    return;
  }
  if (count <= 1U && strcmp(cmd, "q2test") == 0)
  {
    if (AcTest_StartQ2Probe(count == 1U ? values[0] : Q2_PROBE_CRUISE_MMPS)) { TaskApp_Release(); }
    return;
  }
  if (count <= 3U && strcmp(cmd, "acfix") == 0)
  {
    if (AcTest_StartWithCorrection(count >= 1U ? values[0] : AC_TEST_CRUISE_MMPS,
        count >= 2U ? values[1] : AC_TEST_REL_DEG,
        count == 3U ? values[2] : AC_TEST_CORRECTION_REL_DEG)) { TaskApp_Release(); }
    return;
  }
  if (count <= 2U && strcmp(cmd, "ac") == 0)
  {
    if (AcTest_Start(count >= 1U ? values[0] : AC_TEST_CRUISE_MMPS,
                    count == 2U ? values[1] : AC_TEST_REL_DEG)) { TaskApp_Release(); }
    return;
  }
  if (count <= 1U && strcmp(cmd, "go") == 0)
  {
    if (LineTrack_Start(count == 1U ? values[0] : CHASSIS_CRUISE_MMPS))
    {
      TaskApp_Release();
      AcTest_Release();
      HeadingHold_Stop();
    }
    return;
  }
  if (count == 1U && strcmp(cmd, "imu") == 0)
  {
    if (HeadingHold_StartTurn(values[0]))
    {
      TaskApp_Release();
      AcTest_Release();
      LineTrack_Stop();
    }
    return;
  }
  if (count <= 2U && strcmp(cmd, "head") == 0)
  {
    if (HeadingHold_Start(count >= 1U ? values[0] : CHASSIS_CRUISE_MMPS,
                          count == 2U ? values[1] : 0))
    {
      TaskApp_Release();
      AcTest_Release();
      LineTrack_Stop();
    }
    return;
  }
  if (count == 2U && strcmp(cmd, "tpd") == 0)
  {
    (void)LineTrack_SetGains(values[0], values[1]);
    return;
  }
  if (count == 2U && strcmp(cmd, "hpd") == 0)
  {
    (void)HeadingHold_SetGains(values[0], values[1]);
    return;
  }
  if (count == 0U)
  {
    if (strcmp(cmd, "stop") == 0)
    {
      TaskApp_Release();
      AcTest_Release();
      LineTrack_Stop();
      HeadingHold_Stop();
      Motor_StopAll();
    }
#ifdef MOTOR_SPIN_TEST
    else if (strcmp(cmd, "spin_status") == 0) { g_spin_reply = 3U; }
    else if (strcmp(cmd, "spin_dump") == 0)
    {
      g_spin_error = MotorSpin_BeginRead();
      if (g_spin_error == MOTOR_OK)
      {
        g_spin_read_index = 0U;
        g_spin_read_phase = 1U;
      }
      else { g_spin_reply = 4U; }
    }
#endif
    return;
  }
#ifdef MOTOR_SPIN_TEST
  if (count == 3U && strcmp(cmd, "spin_step") == 0)
  {
    g_spin_error = MotorSpin_Start(values[0], values[1], (uint32_t)values[2]);
    if (g_spin_error == MOTOR_OK) { TaskApp_Release(); }
    g_spin_reply = g_spin_error == MOTOR_OK ? 3U : 4U;
    return;
  }
  if (count == 3U && (strcmp(cmd, "wheel1_step") == 0 || strcmp(cmd, "wheel2_step") == 0))
  {
    Motor_Id selected = cmd[5] == '1' ? MOTOR_1 : MOTOR_2;
    g_spin_error = MotorSpin_StartWheel(selected, values[0], values[1], (uint32_t)values[2]);
    if (g_spin_error == MOTOR_OK) { TaskApp_Release(); }
    g_spin_reply = g_spin_error == MOTOR_OK ? 3U : 4U;
    return;
  }
#endif
  if (count == 1U)
  {
    int32_t value = values[0];
    if (strcmp(cmd, "acgate") == 0)
    {
      (void)AcTest_SetEntryTurnAngle(value);
    }
    else if (strcmp(cmd, "scope") == 0 && value >= 0 && value <= 8)
    {
      g_scope = (uint8_t)value;
      g_last_send = HAL_GetTick();
    }
    else if (strcmp(cmd, "accel") == 0)
    {
      (void)Motor_SetStartupAcceleration(value);
    }
    else if (value == 0 || value == 1)
    {
      if (strcmp(cmd, "led") == 0) { TaskApp_ManualIndicators(); LED_Set(value != 0); }
      else if (strcmp(cmd, "buzzer") == 0) { TaskApp_ManualIndicators(); Buzzer_Set(value != 0); }
    }
    return;
  }
  if (count < 2U || values[0] < 1 || values[0] > MOTOR_COUNT)
  {
    return;
  }
  Motor_Id id = (Motor_Id)(values[0] - 1);
  if (count == 2U && strcmp(cmd, "motor") == 0 &&
      values[1] >= -1000 && values[1] <= 1000)
  {
    AcTest_Release();
    LineTrack_Stop();
    HeadingHold_Stop();
    Motor_Result result = Motor_SetOutput(id, (int16_t)values[1]);
    if (result == MOTOR_OK) { TaskApp_Release(); }
#ifdef MOTOR_SPIN_TEST
    if (result != MOTOR_OK) { g_spin_error = result; g_spin_reply = 4U; }
#else
    (void)result;
#endif
  }
  else if (count == 2U && strcmp(cmd, "speed") == 0)
  {
    Motor_Result result = Motor_SetSpeed(id, values[1]);
    if (result == MOTOR_OK)
    {
      TaskApp_Release();
      AcTest_Release();
      LineTrack_Stop();
      HeadingHold_Stop();
    }
#ifdef MOTOR_SPIN_TEST
    if (result != MOTOR_OK) { g_spin_error = result; g_spin_reply = 4U; }
#else
    (void)result;
#endif
  }
  else if (count == 3U && strcmp(cmd, "pi") == 0)
  {
    Motor_Result result = Motor_SetSpeedGains(id, values[1], values[2]);
#ifdef MOTOR_SPIN_TEST
    if (result != MOTOR_OK) { g_spin_error = result; g_spin_reply = 4U; }
#else
    (void)result;
#endif
  }
}
void DebugSerial_Init(void)
{
  g_key_head = g_key_tail = g_key_count = 0U;
  g_length = g_sent = 0U;
  g_command_length = g_discard = g_scope = 0U;
  g_last_send = HAL_GetTick();
#ifdef MOTOR_SPIN_TEST
  g_spin_read_index = 0U;
  g_spin_read_phase = g_spin_reply = 0U;
#endif
}
#ifdef MOTOR_SPIN_TEST
/* 固定10通道；0双轮元数据、5/6单轮元数据、1采样、2结束、3状态、4拒绝。 */
static void spin_frame(const int32_t values[10])
{
  fw_prefix();
  for (uint8_t i = 0U; i < 10U; i++)
  {
    number(values[i]);
    append(i == 9U ? '\n' : ',');
  }
}

/* true表示本轮由测试协议占用输出；采样期间不发送普通遥测。 */
static bool spin_telemetry(void)
{
  MotorSpin_Info info;
  MotorSpin_GetInfo(&info);
  if (g_spin_reply)
  {
    int32_t values[10] = {g_spin_reply, info.sequence,
        g_spin_reply == 4U ? g_spin_error : info.state, info.count, info.reason};
    if (g_spin_reply == 3U)
    {
      Motor_SpeedSample left = {0}, right = {0};
      (void)Motor_GetSpeedSample(MOTOR_1, &left);
      (void)Motor_GetSpeedSample(MOTOR_2, &right);
      values[5] = (int32_t)HAL_GetTick();
      values[6] = left.speed_milli;
      values[7] = right.speed_milli;
      values[8] = Motor_GetOutput(MOTOR_1);
      values[9] = Motor_GetOutput(MOTOR_2);
    }
    g_spin_reply = 0U;
    spin_frame(values);
    return true;
  }
  if (info.state == MOTOR_SPIN_READY && g_spin_read_phase == 0U)
  {
    if (MotorSpin_BeginRead() != MOTOR_OK) { return true; }
    g_spin_read_phase = 1U;
    g_spin_read_index = 0U;
  }
  if (g_spin_read_phase == 1U)
  {
    int32_t values[10] = {info.mode == 0U ? 0 : 4 + info.mode, info.sequence, MOTOR_SPIN_POINTS, 1,
        info.from, info.to, info.kp[0], info.ki[0], info.kp[1], info.ki[1]};
    spin_frame(values);
    g_spin_read_phase = 2U;
    g_spin_last_frame_ms = HAL_GetTick() - SPIN_REPLAY_PERIOD_MS;
  }
  else if (g_spin_read_phase == 2U && g_spin_read_index < info.count)
  {
    /* 限速回放，留出蓝牙吞吐余量，不影响原始1 ms采样。 */
    if ((uint32_t)(HAL_GetTick() - g_spin_last_frame_ms) < SPIN_REPLAY_PERIOD_MS) { return true; }
    g_spin_last_frame_ms = HAL_GetTick();
    MotorSpin_Point point;
    if (MotorSpin_Read(g_spin_read_index, &point) != MOTOR_OK) { return true; }
    int32_t left = info.mode == 2U ? 0 : info.to;
    int32_t right = info.mode == 0U ? -info.to : info.mode == 2U ? info.to : 0;
    int32_t values[10] = {1, info.sequence, g_spin_read_index, point.elapsed_ms,
        left, right, point.speed[0], point.speed[1], point.pwm[0], point.pwm[1]};
    spin_frame(values);
    g_spin_read_index++;
  }
  else if (g_spin_read_phase == 2U)
  {
    int32_t values[10] = {2, info.sequence, info.count, info.reason};
    spin_frame(values);
    g_spin_read_phase = 3U;
  }
  else if (g_spin_read_phase == 3U)
  {
    /* 仅在上一帧已全部进入UART队列后释放采样缓冲。 */
    MotorSpin_Release();
    g_spin_read_phase = 0U;
  }
  else { return info.state != MOTOR_SPIN_IDLE; }
  return true;
}
#endif
/* 定点速度：0.001 原始脉冲/0.5 ms，不引入浮点 printf。 */
static void speed_field(int32_t milli)
{
  uint32_t magnitude = milli < 0 ? 0U - (uint32_t)milli : (uint32_t)milli;
  if (milli < 0) { append('-'); }
  number((int32_t)(magnitude / 1000U));
  append('.');
  append((char)('0' + magnitude / 100U % 10U));
  append((char)('0' + magnitude / 10U % 10U));
  append((char)('0' + magnitude % 10U));
  append(',');
}
static void ac_telemetry(bool correction)
{
  AcTest_Status status;
  AcTest_GetStatus(&status);
  fw_prefix();
  field((int32_t)HAL_GetTick());
  field((int32_t)status.elapsed_ms);
  if (correction)
  {
    field((int32_t)status.line_elapsed_ms);
    field((int32_t)status.correction_elapsed_ms);
  }
  field(status.heading.error_01deg);
  if (correction) { field(status.heading.rate_01dps); }
  field(status.heading.dv_mmps);
  field(status.heading.base_mmps);
  binary_field(status.bitmap);
  number(status.state);
  append('\n');
}
static void q2_probe_telemetry(void)
{
  AcTest_Status status;
  AcTest_GetStatus(&status);
  fw_prefix();
  field((int32_t)HAL_GetTick());
  field((int32_t)status.elapsed_ms);
  field((int32_t)status.line_elapsed_ms);
  field((int32_t)status.probe_arc_ms);
  field(status.probe_yaw_01deg);
  field(status.probe_exit_error_01deg);
  field(status.probe_rate_01dps);
  field(status.probe_line.error_01mm);
  field(status.probe_line.dv_mmps);
  field(status.probe_line.base_mmps);
  binary_field(status.bitmap);
  number(status.state);
  append('\n');
}

static void heading_telemetry(void)
{
  HeadingHold_Status status;
  HeadingHold_GetStatus(&status);
  fw_prefix();
  field((int32_t)HAL_GetTick());
  field(status.error_01deg);
  field(status.rate_01dps);
  field(status.dv_mmps);
  field(status.base_mmps);
  number(status.state);
  append('\n');
}
static void line_telemetry(void)
{
  LineTrack_Status status;
  LineTrack_GetStatus(&status);
  fw_prefix();
  field((int32_t)HAL_GetTick());
  field(status.error_01mm);
  field(status.dv_mmps);
  field(status.base_mmps);
  binary_field(status.bitmap);
  number(status.state);
  append('\n');
}
static void startup_telemetry(void)
{
  fw_prefix();
  field((int32_t)HAL_GetTick());
  for (uint8_t i = 0U; i < MOTOR_COUNT; ++i)
  {
    Motor_SpeedSample sample = {0};
    (void)Motor_GetSpeedSample((Motor_Id)i, &sample);
    speed_field(sample.speed_milli);
    speed_field(sample.reference_milli);
    speed_field(sample.target_milli);
    number(Motor_GetOutput((Motor_Id)i));
    append(i + 1U == MOTOR_COUNT ? '\n' : ',');
  }
}
static void response_telemetry(void)
{
  Motor_Id id = (Motor_Id)(g_scope - 1U);
  Motor_SpeedSample sample = {0};
  (void)Motor_GetSpeedSample(id, &sample);
  fw_prefix();
  /* 无额外采样数组：时间戳、2 ms 均速、速度目标、有符号实际 PWM。 */
  field((int32_t)HAL_GetTick());
  speed_field(sample.speed_milli);
  speed_field(sample.target_milli);
  number(Motor_GetOutput(id)); append('\n');
}
static void telemetry(void)
{
  Icm45686_Sample sample;
  fw_prefix();
  for (uint8_t i = 0U; i < 2U; i++)
  {
    Motor_SpeedSample sample_speed = {0};
    (void)Motor_GetSpeedSample((Motor_Id)i, &sample_speed);
    int16_t output = Motor_GetOutput((Motor_Id)i);
    pulse_field(sample_speed.display_counts); /* 最近完整 20 ms 窗口的均速，单位：脉冲/0.5 ms。 */
    field(Motor_GetDirection((Motor_Id)i));
    field(output < 0 ? -output : output);
    field(sample_speed.pwm_target < 0 ? -sample_speed.pwm_target : sample_speed.pwm_target);
  }
  /* 二进制文本按 bit7 到 bit0 输出；仍是一个 FireWater 数值通道。 */
  binary_field(Grayscale_Read());
  if (Icm45686_GetLatest(&sample) == ICM45686_OK)
  {
    for (uint8_t i = 0U; i < 3U; i++) { field(sample.accel_raw[i]); }
    for (uint8_t i = 0U; i < 3U; i++)
    {
      number(sample.gyro_raw[i]);
      if (i != 2U) { append(','); }
    }
  }
  else
  {
    /* 无效读数使用 nan，避免伪装成真实零值；不改变通道数。 */
    const char *invalid = "nan,nan,nan,nan,nan,nan";
    while (*invalid) { append(*invalid++); }
  }
  append('\n');
}
void DebugSerial_Task(void)
{
  Key_Event event;
  if (Key_ReadEvent(&event))
  {
    TaskApp_OnKeyEvent(&event);
    if (event.type == KEY_EVENT_PRESSED && event.key < KEY_COUNT && g_key_count < KEY_EVENT_QUEUE_SIZE)
    {
      g_key_log[g_key_head] = event.key;
      g_key_head = (uint8_t)((g_key_head + 1U) % KEY_EVENT_QUEUE_SIZE);
      ++g_key_count;
    }
  }
  uint8_t rx_chunk[32];
  uint16_t rx_count = UART_Read(UART_P1, rx_chunk, sizeof(rx_chunk));
  uint16_t written = 0U;
  for (uint16_t i = 0U; i < rx_count; i++)
  {
    uint8_t byte = rx_chunk[i];
    if (byte == '\r' || byte == '\n')
    {
      if (!g_discard && g_command_length)
      {
        g_command[g_command_length] = '\0'; command();
      }
      g_command_length = g_discard = 0U;
    }
    else if (!g_discard)
    {
      if (g_command_length + 1U >= sizeof(g_command)) { g_discard = 1U; }
      else { g_command[g_command_length++] = (char)byte; }
    }
  }
  if (g_sent == g_length)
  {
    g_sent = g_length = 0U;
#ifdef MOTOR_SPIN_TEST
    bool spin_active = spin_telemetry();
    if (!spin_active)
    {
#endif
    if (g_key_count != 0U)
    {
      const char *prefix = "key id=";
      const char *suffix = " pressed\n";
      while (*prefix) { append(*prefix++); }
      number(g_key_log[g_key_tail] + 1U);
      g_key_tail = (uint8_t)((g_key_tail + 1U) % KEY_EVENT_QUEUE_SIZE);
      --g_key_count;
      while (*suffix) { append(*suffix++); }
    }
    uint32_t period = g_scope == 0U ? 50U : (g_scope == 6U ? 20U : (g_scope <= 2U ? 5U : 10U));
    if (!g_length && (uint32_t)(HAL_GetTick() - g_last_send) >= period)
    {
      g_last_send = HAL_GetTick();
      if (g_scope == 6U) { startup_telemetry(); }
      else if (g_scope == 8U) { q2_probe_telemetry(); }
      else if (g_scope == 7U) { ac_telemetry(true); }
      else if (g_scope == 5U) { ac_telemetry(false); }
      else if (g_scope == 4U) { heading_telemetry(); }
      else if (g_scope == 3U) { line_telemetry(); }
      else if (g_scope) { response_telemetry(); }
      else { telemetry(); }
    }
#ifdef MOTOR_SPIN_TEST
    }
#endif
  }
  if (g_sent < g_length)
  {
    (void)UART_Send(UART_P1, (const uint8_t *)&g_tx[g_sent], g_length - g_sent, &written);
    g_sent += written;
  }
}
