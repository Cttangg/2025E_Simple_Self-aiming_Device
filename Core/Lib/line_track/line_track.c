#include "line_track.h"
#include "line_track_config.h"
#include "chassis.h"
#include "chassis_config.h"
#include "grayscale.h"
#include "main.h"
#include <stddef.h>

#define LINE_TRACK_KP_MAX_MILLI 50000
#define LINE_TRACK_KD_MAX_MS 2000

static volatile uint8_t g_state = LINE_TRACK_IDLE;

/* 1 ms 采样中断侧状态。 */
static uint8_t g_h1;
static uint8_t g_h2;
static uint8_t g_prev_bits = 0xFFU;
static uint8_t g_seg_kind;
static volatile uint8_t g_bitmap;
static volatile int16_t g_last_pos;
static int32_t g_sum;
static uint8_t g_valid;
static uint8_t g_wide;

/* 5 ms 前台控制侧状态。 */
static int32_t g_kp = LINE_TRACK_KP_MILLI;
static int32_t g_kd = LINE_TRACK_KD_MS;
static int16_t g_cruise;
static uint32_t g_last_ms;
static uint32_t g_entry_ms;
static LineTrack_Entry g_entry;
static int16_t g_err;
static int32_t g_d_q4;
static int16_t g_base;
static uint16_t g_lost_ms;
static uint16_t g_wide_ms;

static void finish(LineTrack_State reason)
{
  g_state = (uint8_t)reason;
  Chassis_Stop();
}

static bool start(int32_t cruise_mmps, int32_t initial_base_mmps, bool takeover, LineTrack_Entry entry)
{
  uint32_t saved;
  int32_t init_pos;

  if (cruise_mmps < CHASSIS_CRUISE_MIN_MMPS || cruise_mmps > CHASSIS_CRUISE_MAX_MMPS ||
      initial_base_mmps <= 0 || initial_base_mmps > cruise_mmps)
  {
    return false;
  }

  /* 先暂停运行态并初始化前台状态与底盘，成功后再开中断累计，消除半初始化窗口。 */
  g_state = LINE_TRACK_IDLE;
  init_pos = g_last_pos;
  g_cruise = (int16_t)cruise_mmps;
  g_err = (int16_t)init_pos;
  g_d_q4 = 0;
  g_base = (int16_t)initial_base_mmps;
  g_lost_ms = 0U;
  g_wide_ms = 0U;
  g_last_ms = HAL_GetTick();
  g_entry_ms = g_last_ms;
  g_entry = entry;

  if (!takeover)
  {
    Chassis_Reset();
    if (!Chassis_Drive(cruise_mmps, 0))
    {
      g_state = LINE_TRACK_FAULT;
      return false;
    }
  }

  /* 保留表决历史与 g_last_pos，实现零预热平滑重入。 */
  saved = __get_PRIMASK();
  __disable_irq();
  g_sum = 0;
  g_valid = 0U;
  g_wide = 0U;
  g_state = LINE_TRACK_RUNNING;
  __set_PRIMASK(saved);
  return true;
}

bool LineTrack_Start(int32_t cruise_mmps)
{
  return start(cruise_mmps, cruise_mmps, false, LINE_ENTRY_FREE);
}

bool LineTrack_TakeOver(int32_t cruise_mmps, int32_t initial_base_mmps, LineTrack_Entry entry)
{
  /* 前一外环已释放；保留底盘差速及电机目标，下一控制拍更新循迹输出。 */
  return start(cruise_mmps, initial_base_mmps, true, entry);
}

void LineTrack_Stop(void)
{
  if (g_state == LINE_TRACK_RUNNING)
  {
    g_state = LINE_TRACK_IDLE;
  }
}

bool LineTrack_SetGains(int32_t kp_milli, int32_t kd_ms)
{
  if (kp_milli < 0 || kp_milli > LINE_TRACK_KP_MAX_MILLI ||
      kd_ms < 0 || kd_ms > LINE_TRACK_KD_MAX_MS)
  {
    return false;
  }
  g_kp = kp_milli;
  g_kd = kd_ms;
  return true;
}

/* 由1ms中断写入，前台只在出弧时复制历史，停车后读取完整窗口。 */
static volatile GraySample g_history[GRAY_LOG_PRE + 1U];
static volatile GraySample g_windows[GRAY_LOG_WINDOWS][GRAY_LOG_SIZE];
static volatile uint8_t g_history_next, g_window_count, g_pending;
static volatile uint8_t g_filled[GRAY_LOG_WINDOWS];

void LineTrack_ResetLog(void)
{
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  g_window_count = g_pending = 0U;
  __set_PRIMASK(saved);
}

void LineTrack_GetArcStatus(LineTrack_Status *out)
{
  LineTrack_GetStatus(out);
  if (out->state != LINE_TRACK_RUNNING || out->bitmap != 0U) { return; }
  /* 在同一拍取判定位图和历史尾帧，避免跨中断错位。 */
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  out->bitmap = g_bitmap;
  uint8_t n = g_window_count;
  if (out->bitmap == 0U && n < GRAY_LOG_WINDOWS)
  {
    uint8_t pos = g_history_next;
    for (unsigned i = 0; i <= GRAY_LOG_PRE; ++i)
    {
      g_windows[n][i] = g_history[pos];
      if (++pos > GRAY_LOG_PRE) { pos = 0U; }
    }
    g_filled[n] = GRAY_LOG_PRE + 1U;
    g_window_count = n + 1U;
  }
  __set_PRIMASK(saved);
}

uint8_t LineTrack_WindowCount(void) { return g_window_count; }

const volatile GraySample *LineTrack_Window(uint8_t index)
{
  if (index >= g_window_count || g_filled[index] != GRAY_LOG_SIZE) { return NULL; }
  return g_windows[index];
}

static void log_sample(uint8_t raw, uint8_t voted)
{
  GraySample sample = {raw, voted};
  uint8_t pos = g_history_next;
  g_history[pos] = sample;
  g_history_next = pos == GRAY_LOG_PRE ? 0U : pos + 1U;
  /* 即使发生连续误切换，重叠的窗口也能分别采满。 */
  for (uint8_t i = g_pending; i < g_window_count; ++i)
  {
    uint8_t used = g_filled[i];
    g_windows[i][used] = sample;
    g_filled[i] = used + 1U;
    if (used + 1U == GRAY_LOG_SIZE) { g_pending = i + 1U; }
  }
}

void LineTrack_Tick1ms(void)
{
  uint8_t raw = Grayscale_Read();
  /* 3 拍多数表决：任意两拍同为 1 才置位，滤除单拍反光毛刺。 */
  uint8_t bits = (uint8_t)((raw & (g_h1 | g_h2)) | (g_h1 & g_h2));
  g_h2 = g_h1;
  g_h1 = raw;
  log_sample(raw, bits);

  if (bits != g_prev_bits)
  {
    g_prev_bits = bits;
    g_bitmap = bits;
    uint8_t wide = 0U;
    uint8_t found = 0U;
    int32_t best = 0;
    int32_t best_dist = 0;
    int32_t ref = g_last_pos;

    while (bits != 0U)
    {
      uint32_t a = (uint32_t)__builtin_ctz((unsigned int)bits);
      uint32_t run = (uint32_t)__builtin_ctz(~((unsigned int)bits >> a));
      bits &= (uint8_t)~(((1U << run) - 1U) << a);
      if (run >= LINE_TRACK_WIDE_COUNT)
      {
        wide = 1U;
        continue;
      }
      int32_t pos = (int32_t)(2U * a + run - 1U) * (LINE_TRACK_PITCH_01MM / 2) -
                    7 * (LINE_TRACK_PITCH_01MM / 2);
      int32_t dist = pos >= ref ? pos - ref : ref - pos;
      if (!found || dist < best_dist)
      {
        best = pos;
        best_dist = dist;
        found = 1U;
      }
    }

    if (wide != 0U)
    {
      g_seg_kind = 2U;
    }
    else if (found != 0U)
    {
      g_last_pos = (int16_t)best;
      g_seg_kind = 1U;
    }
    else
    {
      g_seg_kind = 0U;
    }
  }

  if (g_state != LINE_TRACK_RUNNING)
  {
    return;
  }

  if (g_seg_kind == 2U)
  {
    g_wide++;
  }
  else if (g_seg_kind == 1U)
  {
    g_sum += g_last_pos;
    g_valid++;
  }
}

void LineTrack_Task(void)
{
  if (g_state != LINE_TRACK_RUNNING)
  {
    return;
  }

  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - g_last_ms) < LINE_TRACK_PERIOD_MS)
  {
    return;
  }
  g_last_ms += LINE_TRACK_PERIOD_MS;
  if ((uint32_t)(now - g_last_ms) >= LINE_TRACK_PERIOD_MS)
  {
    g_last_ms = now;
  }

  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  int32_t sum = g_sum;
  uint8_t valid = g_valid;
  uint8_t wide = g_wide;
  g_sum = 0;
  g_valid = 0U;
  g_wide = 0U;
  __set_PRIMASK(saved);

  if (valid == 0U && wide > 0U)
  {
    g_wide_ms += LINE_TRACK_PERIOD_MS;
    if (g_wide_ms >= LINE_TRACK_WIDE_TIMEOUT_MS)
    {
      finish(LINE_TRACK_WIDE);
    }
    return;
  }
  g_wide_ms = 0U;

  int32_t e;
  int32_t d;
  if (valid == 0U)
  {
    g_lost_ms += LINE_TRACK_PERIOD_MS;
    if (g_lost_ms >= LINE_TRACK_LOST_TIMEOUT_MS)
    {
      finish(LINE_TRACK_LOST);
      return;
    }
    int32_t abs_prev = g_err < 0 ? -g_err : g_err;
    if (abs_prev >= LINE_TRACK_EDGE_01MM)
    {
      e = g_err > 0 ? LINE_TRACK_LOST_HOLD_01MM : -LINE_TRACK_LOST_HOLD_01MM;
    }
    else
    {
      e = g_err;
    }
    d = 0;
  }
  else
  {
    g_lost_ms = 0U;
    e = sum / (int32_t)valid;
    d = e - g_err;
  }
  g_err = (int16_t)e;

  /* 一阶低通滤波微分项（Q4 定点，α = 5/8），避免 8 路阶梯跳变放大尖峰。 */
  g_d_q4 += ((d * 16) - g_d_q4) * 3 / 8;
  int32_t dv = (g_kp * e) / 10000 + (g_kd * g_d_q4) / 800;

  /* 仅限制入弧时的差速目标，保留真实误差、降速和底盘差速斜率限制。 */
#if LINE_TRACK_ENTRY_GUARD_MS > 0
  uint32_t elapsed = now - g_entry_ms;
  if (elapsed < LINE_TRACK_ENTRY_GUARD_MS)
  {
    int32_t min_dv = elapsed < LINE_TRACK_ENTRY_MIN_MS ? LINE_TRACK_ENTRY_MIN_DV_MMPS : 0;
    if (g_entry == LINE_ENTRY_LEFT && dv > -min_dv) { dv = -min_dv; }
    if (g_entry == LINE_ENTRY_RIGHT && dv < min_dv) { dv = min_dv; }
  }
#endif

  int32_t abs_e = e < 0 ? -e : e;
  g_base = (int16_t)Chassis_Base(g_cruise, (LINE_TRACK_SLOW_PER_MM * abs_e) / 10);
  if (!Chassis_Drive(g_base, dv))
  {
    g_state = LINE_TRACK_FAULT;
  }
}

void LineTrack_GetStatus(LineTrack_Status *out)
{
  if (out == NULL)
  {
    return;
  }
  bool running = (g_state == LINE_TRACK_RUNNING);
  out->error_01mm = (int16_t)(running ? g_err : g_last_pos);
  out->dv_mmps = (int16_t)(running ? Chassis_Dv() : 0);
  out->base_mmps = (int16_t)(running ? g_base : 0);
  out->bitmap = g_bitmap;
  out->state = g_state;
}
