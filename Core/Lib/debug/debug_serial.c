#include "debug_serial.h"
#include "main.h"
#include "motor.h"
#include "motor_config.h"
#include "uart.h"
#include "key.h"
#include "key_config.h"
#include "grayscale.h"
#include "chassis_config.h"
#include "line_track.h"
#include "heading_hold.h"
#include "square_track.h"
#include "square_track_config.h"
#include "icm45686.h"
#include "imu_attitude.h"
#include "indicator.h"
#include <string.h>

/* 编码器采样与 PI 在 motor 模块执行；这里仅处理通用串口命令与遥测。 */
#define ENCODER_WINDOW_SAMPLES MOTOR_DISPLAY_WINDOW_TICKS
#define ENCODER_COUNTS_PER_PULSE 4U
static char g_tx[128], g_command[48];
static uint16_t g_length, g_sent;
static uint8_t g_command_length, g_discard;
static uint8_t g_key_log[KEY_EVENT_QUEUE_SIZE], g_key_head, g_key_tail, g_key_count;
static uint32_t g_last_send;
static uint8_t g_scope; /* 0综合；1/2电机5ms；3/4/5外环与正方形循迹10ms；6双轮启动20ms。 */

static void append(char c) { g_tx[g_length++] = c; }
static void fw_prefix(void) { append('f'); append('w'); append(':'); }

static void binary_number(uint8_t bits)
{
  for (int bit = 7; bit >= 0; bit--)
  {
    append((char)('0' + ((bits >> bit) & 1U)));
  }
}

static void binary_field(uint8_t bits)
{
  binary_number(bits);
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

/* 外环持有控制权时，底层调试不得改写电机、内环参数或声光提示。 */
static bool reject_driver_command(const char *cmd)
{
  if (strcmp(cmd, "motor") != 0 && strcmp(cmd, "speed") != 0 &&
      strcmp(cmd, "pi") != 0 && strcmp(cmd, "accel") != 0 &&
      strcmp(cmd, "led") != 0 && strcmp(cmd, "buzzer") != 0)
  {
    return false;
  }
  HeadingHold_Status heading;
  LineTrack_Status line;
  HeadingHold_GetStatus(&heading);
  LineTrack_GetStatus(&line);
  return SquareTrack_Active() || heading.state == HEADING_HOLD_RUNNING || line.state == LINE_TRACK_RUNNING;
}

static void command(void)
{
  char *cmd = g_command;
  char *args;
  int32_t values[3];
  uint8_t count = 0U;

  while (*cmd == ' ' || *cmd == '\t') { cmd++; }
  if (*cmd == '\0') { return; }

  args = cmd;
  while (*args != '\0' && *args != ' ' && *args != '\t') { args++; }
  if (*args != '\0') { *args++ = '\0'; }

  for (;;)
  {
    while (*args == ' ' || *args == '\t') { args++; }
    if (*args == '\0') { break; }
    if (count == 3U || !read_integer(&args, &values[count])) { return; }
    count++;
  }

  if (reject_driver_command(cmd)) { return; }

  if ((count == 1U || count == 2U) && strcmp(cmd, "sq") == 0)
  {
    if (values[0] >= 0 && values[0] <= (int32_t)SQUARE_TRACK_MAX_LAPS)
    {
      HeadingHold_Stop();
      (void)SquareTrack_Start((uint8_t)values[0],
                              count == 2U ? values[1] : SQUARE_TRACK_CRUISE_MMPS);
    }
    return;
  }
  if (count == 3U && strcmp(cmd, "sqturn") == 0)
  {
    (void)SquareTrack_SetTurnProfile(values[0], values[1], values[2]);
    return;
  }
  if (count == 3U && strcmp(cmd, "sqcfg") == 0)
  {
    if (values[0] >= 0 && values[0] <= 1 && values[1] >= 1 && values[1] <= 255)
    {
      (void)SquareTrack_SetTrigger((uint8_t)values[0], (uint8_t)values[1], values[2]);
    }
    return;
  }
  if (count <= 1U && strcmp(cmd, "go") == 0)
  {
    SquareTrack_Stop();
    if (LineTrack_Start(count == 1U ? values[0] : CHASSIS_CRUISE_MMPS))
    {
      HeadingHold_Stop();
    }
    return;
  }
  if (count == 1U && strcmp(cmd, "imu") == 0)
  {
    SquareTrack_Stop();
    if (HeadingHold_StartTurn(values[0]))
    {
      LineTrack_Stop();
    }
    return;
  }
  if (count <= 2U && strcmp(cmd, "head") == 0)
  {
    SquareTrack_Stop();
    if (HeadingHold_Start(count >= 1U ? values[0] : CHASSIS_CRUISE_MMPS,
                          count == 2U ? values[1] : 0))
    {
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
      SquareTrack_Stop();
      LineTrack_Stop();
      HeadingHold_Stop();
      Motor_StopAll();
    }
    return;
  }
  if (count == 1U)
  {
    int32_t value = values[0];
    if (strcmp(cmd, "scope") == 0 && value >= 0 && value <= 6)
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
      if (strcmp(cmd, "led") == 0) { LED_Set(value != 0); }
      else if (strcmp(cmd, "buzzer") == 0) { Buzzer_Set(value != 0); }
    }
    return;
  }
  if (count < 2U || values[0] < 1 || values[0] > MOTOR_COUNT) { return; }
  Motor_Id id = (Motor_Id)(values[0] - 1);
  if (count == 2U && strcmp(cmd, "motor") == 0 &&
      values[1] >= -1000 && values[1] <= 1000)
  {
    LineTrack_Stop();
    HeadingHold_Stop();
    (void)Motor_SetOutput(id, (int16_t)values[1]);
  }
  else if (count == 2U && strcmp(cmd, "speed") == 0)
  {
    if (Motor_SetSpeed(id, values[1]) == MOTOR_OK)
    {
      LineTrack_Stop();
      HeadingHold_Stop();
    }
  }
  else if (count == 3U && strcmp(cmd, "pi") == 0)
  {
    (void)Motor_SetSpeedGains(id, values[1], values[2]);
  }
}

void DebugSerial_Init(void)
{
  g_key_head = g_key_tail = g_key_count = 0U;
  g_length = g_sent = 0U;
  g_command_length = g_discard = g_scope = 0U;
  g_last_send = HAL_GetTick();
}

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

static void square_telemetry(void)
{
  SquareTrack_Status status;
  SquareTrack_GetStatus(&status);
  fw_prefix();
  field((int32_t)HAL_GetTick());
  field((int32_t)status.elapsed_ms);
  field(status.state);
  field(status.corner_cnt);
  field(status.edge_mm);
  field(status.turn_01deg);
  binary_field(status.bitmap);
  field(status.err_01mm);
  field(status.dv_mmps);
  field(status.base_mmps);
  number(status.error);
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
  number(Motor_GetOutput(id));
  append('\n');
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
    pulse_field(sample_speed.display_counts);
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
    if (event.type == KEY_EVENT_PRESSED && SquareTrack_Active())
    {
      SquareTrack_Stop();
    }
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
        g_command[g_command_length] = '\0';
        command();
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
      else if (g_scope == 5U) { square_telemetry(); }
      else if (g_scope == 4U) { heading_telemetry(); }
      else if (g_scope == 3U) { line_telemetry(); }
      else if (g_scope) { response_telemetry(); }
      else { telemetry(); }
    }
  }
  if (g_sent < g_length)
  {
    (void)UART_Send(UART_P1, (const uint8_t *)&g_tx[g_sent], g_length - g_sent, &written);
    g_sent += written;
  }
}
