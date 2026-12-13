#include "motor.h"
#include "motor_port.h"
#include "motor_config.h"
#include "motor_spin_test.h"
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#define MOTOR_REVERSE_WAIT_TICKS \
  ((uint8_t)((MOTOR_REVERSE_WAIT_MS * MOTOR_CONTROL_HZ + 999U) / 1000U))

typedef struct
{
  int16_t applied;
  int16_t pending;
  uint8_t forward;
  uint8_t settle_ticks;
  bool reversing;
} Motor_State;

typedef struct
{
  int64_t total;
  int32_t sum;
  int32_t speed_milli;
  int32_t display_sum;
  int32_t display_counts;
  int32_t target;
  int32_t reference;
  int32_t kp;
  int32_t ki;
  int32_t integral_milli;
  int32_t feedforward_milli;
  int16_t window[MOTOR_SPEED_WINDOW_TICKS];
  int16_t pwm_target;
  uint16_t previous_count;
  bool enabled;
  bool starting;
} Motor_SpeedState;

static Motor_State g_motor[MOTOR_COUNT];
static Motor_SpeedState g_speed[MOTOR_COUNT];
static volatile bool g_ready;
static uint8_t g_window_index;
static uint8_t g_control_ticks;
static uint8_t g_display_ticks;
static uint32_t g_startup_accel = MOTOR_STARTUP_ACCEL_MMPS2;
static int32_t g_startup_step = (int32_t)MOTOR_STARTUP_STEP_MILLI;

#ifdef MOTOR_SPIN_TEST
#ifdef MOTOR_TUNING_TRACE
#error "SpinTest must not enable the SWD tuning trace"
#endif
static volatile struct
{
  MotorSpin_Info info;
  int32_t speed[MOTOR_SPIN_POINTS][2];
  int16_t pwm[MOTOR_SPIN_POINTS][2];
  uint16_t time[MOTOR_SPIN_POINTS];
  uint32_t capture_start_ms;
  uint16_t age, stable, wrong, imbalance, hold;
} g_spin;
static void spin_before_control(void);
static void spin_after_control(void);
#endif

#ifdef MOTOR_TUNING_TRACE
/* 仅调参构建启用：停机后经SWD读出，正式构建不占代码或RAM。 */
typedef struct
{
  int32_t speed_milli;
  int16_t pwm;
  uint16_t elapsed_ms;
} Motor_TracePoint;

volatile struct
{
  uint32_t count;
  uint32_t motor;
  int32_t target;
  int32_t initial_speed;
  uint32_t trigger_ms;
  Motor_TracePoint points[256];
} g_motor_trace;
#endif

extern TIM_HandleTypeDef htim1;

static inline bool valid(Motor_Id id)
{
  return (unsigned)id < MOTOR_COUNT;
}

static void apply(uint8_t id, int16_t value)
{
  Motor_State *m = &g_motor[id];
  if (value != 0)
  {
    m->forward = (uint8_t)(value > 0);
    MotorPort_SetDirection(id, m->forward);
  }
  MotorPort_SetDuty(id, (uint16_t)(value < 0 ? -value : value));
  m->applied = value;
}

Motor_Result Motor_Init(void)
{
  uint32_t clock;

  if (g_ready)
  {
    return MOTOR_OK;
  }

  clock = HAL_RCC_GetPCLK2Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE2) != 0U)
  {
    clock *= 2U;
  }
  if (htim1.Instance != TIM1 || htim1.State != HAL_TIM_STATE_READY ||
      TIM1->PSC != 71U || TIM1->ARR != 499U || TIM1->RCR != 0U ||
      (TIM1->SMCR & TIM_SMCR_SMS) != 0U ||
      (TIM1->CR1 & (TIM_CR1_CMS | TIM_CR1_DIR)) != 0U ||
      clock != (TIM1->PSC + 1U) * (TIM1->ARR + 1U) * MOTOR_SAMPLE_HZ)
  {
    return MOTOR_ERR_HARDWARE;
  }
  if (MotorPort_Init() != 0)
  {
    return MOTOR_ERR_HARDWARE;
  }

  memset(g_motor, 0, sizeof(g_motor));
  memset(g_speed, 0, sizeof(g_speed));
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    g_speed[i].previous_count = MotorPort_EncoderCount(i);
    g_speed[i].kp = MOTOR_SPEED_KP_MILLI;
    g_speed[i].ki = MOTOR_SPEED_KI_MILLI;
    g_motor[i].forward = 1U;
  }

  g_window_index = 0U;
  g_control_ticks = 0U;
  g_display_ticks = 0U;
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
  HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
  g_ready = true;
  if (HAL_TIM_Base_Start_IT(&htim1) != HAL_OK)
  {
    g_ready = false;
    return MOTOR_ERR_HARDWARE;
  }
  return MOTOR_OK;
}

/* 仅由已校验参数且持有临界区的前台入口，或 TIM1 控制中断调用。 */
static void set_output(uint8_t id, int16_t value)
{
  Motor_State *m = &g_motor[id];

  if (value == 0)
  {
    /* 停止后仍保留归零间隔，立即请求反转不能绕过等待。 */
    if (m->applied != 0 && !m->reversing)
    {
      m->settle_ticks = MOTOR_REVERSE_WAIT_TICKS;
    }
    m->pending = 0;
    m->reversing = false;
    apply(id, 0);
  }
  else if (m->reversing)
  {
    /* 换向等待期间若目标切回原运动方向，立即取消等待恢复同向输出。 */
    if ((value > 0) == (m->forward != 0U))
    {
      m->reversing = false;
      m->settle_ticks = 0U;
      m->pending = 0;
      apply(id, value);
    }
    else
    {
      m->pending = value;
    }
  }
  else if (((value > 0) != (m->forward != 0U)) &&
           (m->applied != 0 || m->settle_ticks != 0U))
  {
    if (m->applied != 0)
    {
      m->settle_ticks = MOTOR_REVERSE_WAIT_TICKS;
    }
    apply(id, 0);
    m->pending = value;
    m->reversing = true;
  }
  else
  {
    apply(id, value);
  }
}

static void stop_locked(uint8_t id)
{
  g_speed[id].enabled = false;
  g_speed[id].target = 0;
  g_speed[id].reference = 0;
  g_speed[id].starting = false;
  g_speed[id].integral_milli = 0;
  g_speed[id].feedforward_milli = 0;
  g_speed[id].pwm_target = 0;
  set_output(id, 0);
}

static void stop_all_locked(void)
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) { stop_locked(i); }
}

Motor_Result Motor_SetOutput(Motor_Id id, int16_t value)
{
  uint32_t saved;

  if (!valid(id) || value < -1000 || value > 1000)
  {
    return MOTOR_ERR_PARAM;
  }
  if (!g_ready)
  {
    return MOTOR_ERR_NOT_READY;
  }

#ifdef MOTOR_SPIN_TEST
  /* 测试版只允许测试状态机成对驱动，单轮停止也必须停止两轮。 */
  if (value != 0) { return MOTOR_ERR_PARAM; }
  Motor_StopAll();
  return MOTOR_OK;
#endif
  saved = __get_PRIMASK();
  __disable_irq();
  g_speed[id].enabled = false;
  g_speed[id].target = 0;
  g_speed[id].reference = 0;
  g_speed[id].starting = false;
  g_speed[id].integral_milli = 0;
  g_speed[id].feedforward_milli = 0;
  g_speed[id].pwm_target = 0;
  set_output((uint8_t)id, value);
  __set_PRIMASK(saved);
  return MOTOR_OK;
}

static void drive_tick(void)
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    Motor_State *m = &g_motor[i];
    if (m->settle_ticks != 0U && --m->settle_ticks == 0U && m->reversing)
    {
      m->reversing = false;
      apply(i, m->pending);
    }
  }
}

Motor_Result Motor_Stop(Motor_Id id)
{
  return Motor_SetOutput(id, 0);
}

void Motor_StopAll(void)
{
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
#ifdef MOTOR_SPIN_TEST
  if (g_spin.info.state >= MOTOR_SPIN_WAIT_STOP && g_spin.info.state <= MOTOR_SPIN_CAPTURE)
  {
    g_spin.info.reason = MOTOR_SPIN_ABORTED;
    g_spin.info.state = MOTOR_SPIN_COAST;
    g_spin.age = g_spin.stable = 0U;
  }
#endif
  if (g_ready) { stop_all_locked(); }
  __set_PRIMASK(saved);
}

int16_t Motor_GetOutput(Motor_Id id)
{
  return valid(id) ? g_motor[id].applied : 0;
}

Motor_Result Motor_ReadEncoderCount(Motor_Id id, uint16_t *count)
{
  if (!valid(id) || count == NULL)
  {
    return MOTOR_ERR_PARAM;
  }
  if (!g_ready)
  {
    return MOTOR_ERR_NOT_READY;
  }
  *count = MotorPort_EncoderCount((uint8_t)id);
  return MOTOR_OK;
}

int8_t Motor_GetDirection(Motor_Id id)
{
  return valid(id) ? (g_motor[id].forward ? 1 : -1) : 0;
}

static inline int32_t limit_output(int32_t value)
{
  if (value > 1000000)
  {
    return 1000000;
  }
  if (value < -1000000)
  {
    return -1000000;
  }
  return value;
}

/* 只在设置目标时计算，输出单位为PWM千分比的1/1000。
 * 反向未标定，不套用正向模型；零/低速不引入截距导致的输出跳变。 */
static int32_t speed_feedforward(uint8_t id, int32_t target)
{
  int32_t slope, offset, output;

  if (target <= MOTOR_FF_START_SPEED_MILLI)
  {
    return 0;
  }
  slope = id == MOTOR_1 ? MOTOR1_FF_SLOPE_Q100000 : MOTOR2_FF_SLOPE_Q100000;
  offset = id == MOTOR_1 ? MOTOR1_FF_OFFSET_Q100000 : MOTOR2_FF_OFFSET_Q100000;
  output = limit_output((slope * target + offset) / 100);
  if (target < MOTOR_FF_FULL_SPEED_MILLI)
  {
    output = output * (target - MOTOR_FF_START_SPEED_MILLI) /
        (MOTOR_FF_FULL_SPEED_MILLI - MOTOR_FF_START_SPEED_MILLI);
  }
  return output;
}

/* 计算 (int64_t)gain * value / (1000 * extra_div)，钳位至 [-2000000, +2000000]。
 * 使用 32x32->64 硬件乘法与 32 位硬件 UDIV，彻底消除 64 位软除法库 __udivmoddi4。
 */
static int32_t scale_gain_clamped(uint32_t gain, int32_t value, uint32_t extra_div)
{
  uint32_t mag = (value < 0) ? (0U - (uint32_t)value) : (uint32_t)value;
  uint64_t prod = (uint64_t)gain * (uint64_t)mag;
  uint64_t limit = (uint64_t)2000000U * 1000U * (uint64_t)extra_div;
  uint32_t step1;

  if (prod >= limit)
  {
    return (value < 0) ? -2000000 : 2000000;
  }

  if (prod <= UINT32_MAX)
  {
    step1 = (uint32_t)prod / 1000U;
  }
  else
  {
    uint32_t hi = (uint32_t)(prod >> 16);
    uint32_t lo = ((hi % 1000U) << 16) | (uint32_t)(prod & 0xFFFFU);
    step1 = ((hi / 1000U) << 16) + (lo / 1000U);
  }

  if (extra_div > 1U)
  {
    step1 /= extra_div;
  }
  return (value < 0) ? -(int32_t)step1 : (int32_t)step1;
}

static int32_t speed_proportional(uint8_t id, int32_t kp, int32_t target, int32_t error)
{
  uint32_t gain = (uint32_t)kp;
  if ((target > 0 && error < 0) || (target < 0 && error > 0))
  {
    uint32_t magnitude = error < 0 ? (0U - (uint32_t)error) : (uint32_t)error;
    uint32_t extra = id == MOTOR_1 ? MOTOR1_BRAKE_GAIN_EXTRA_PERCENT : MOTOR2_BRAKE_GAIN_EXTRA_PERCENT;
    if (magnitude > MOTOR_BRAKE_BLEND_SPEED_MILLI)
    {
      magnitude = MOTOR_BRAKE_BLEND_SPEED_MILLI;
    }
    gain = gain * (1000U + magnitude * extra * 10U / MOTOR_BRAKE_BLEND_SPEED_MILLI) / 1000U;
  }
  return scale_gain_clamped(gain, error, 1U);
}

static void speed_control(uint8_t id)
{
  Motor_SpeedState *s = &g_speed[id];
  int32_t error, proportional, integral_step, integral, base;

  if (!s->enabled)
  {
    return;
  }

  if (g_motor[id].settle_ticks != 0U)
  {
    /* 执行器等待时冻结积分，恢复后按最新误差计算位置式比例项。 */
    s->pwm_target = 0;
    return;
  }

  if (s->starting)
  {
    int32_t delta = s->target - s->reference;
    if (delta > g_startup_step)
    {
      delta = g_startup_step;
    }
    else if (delta < -g_startup_step)
    {
      delta = -g_startup_step;
    }
    s->reference += delta;
    s->feedforward_milli = speed_feedforward(id, s->reference);
    s->starting = (s->reference != s->target);
  }
  error = s->reference - s->speed_milli;

  proportional = speed_proportional(id, s->kp, s->reference, error);
  integral_step = scale_gain_clamped((uint32_t)s->ki, error, MOTOR_CONTROL_HZ);
  integral = limit_output(s->integral_milli + integral_step);
  base = s->feedforward_milli + proportional;
  /* 积分最多推进到总输出的限幅边界；已饱和则冻结，允许反向积分解饱和。 */
  if (base + integral > 1000000 && integral_step > 0)
  {
    integral = 1000000 - base;
    if (integral < s->integral_milli)
    {
      integral = s->integral_milli;
    }
  }
  else if (base + integral < -1000000 && integral_step < 0)
  {
    integral = -1000000 - base;
    if (integral > s->integral_milli)
    {
      integral = s->integral_milli;
    }
  }
  s->integral_milli = integral;
  s->pwm_target = (int16_t)(limit_output(base + integral) / 1000);
  set_output(id, s->pwm_target);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim != &htim1 || !g_ready)
  {
    return;
  }

  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    Motor_SpeedState *s = &g_speed[i];
    uint16_t now = MotorPort_EncoderCount(i);
    uint16_t difference = (uint16_t)(now - s->previous_count);
    int32_t delta = (difference < 32768U ? (int32_t)difference : (int32_t)difference - 65536) *
        MotorPort_Binding(i)->encoder_sign;
    int16_t win_delta;

    if (delta > 32767)
    {
      win_delta = 32767;
    }
    else if (delta < -32767)
    {
      win_delta = -32767;
    }
    else
    {
      win_delta = (int16_t)delta;
    }

    s->previous_count = now;
    s->total += delta;
    s->sum += (int32_t)win_delta - (int32_t)s->window[g_window_index];
    s->window[g_window_index] = win_delta;
    s->speed_milli = s->sum * 1000 / (int32_t)(4U * MOTOR_SPEED_WINDOW_TICKS);
    s->display_sum += delta;
  }

  if (++g_window_index == MOTOR_SPEED_WINDOW_TICKS)
  {
    g_window_index = 0U;
  }
  if (++g_display_ticks == MOTOR_DISPLAY_WINDOW_TICKS)
  {
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
      g_speed[i].display_counts = g_speed[i].display_sum;
      g_speed[i].display_sum = 0;
    }
    g_display_ticks = 0U;
  }
  if (++g_control_ticks == MOTOR_CONTROL_DIVIDER)
  {
    g_control_ticks = 0U;
#ifdef MOTOR_SPIN_TEST
    spin_before_control();
#endif
    drive_tick();
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
      speed_control(i);
    }
#ifdef MOTOR_SPIN_TEST
    spin_after_control();
#endif
#ifdef MOTOR_TUNING_TRACE
    if (g_motor_trace.target != 0 && g_motor_trace.count < 256U)
    {
      uint32_t index = g_motor_trace.count;
      uint8_t id = (uint8_t)g_motor_trace.motor;
      g_motor_trace.points[index].speed_milli = g_speed[id].speed_milli;
      g_motor_trace.points[index].pwm = g_motor[id].applied;
      g_motor_trace.points[index].elapsed_ms = (uint16_t)(HAL_GetTick() - g_motor_trace.trigger_ms);
      g_motor_trace.count = index + 1U;
    }
#endif
  }
}

static void set_speed_locked(uint8_t id, int32_t target_milli)
{
  Motor_SpeedState *s = &g_speed[id];
  if (!s->enabled)
  {
    /* 从当前反馈接入，避免手动行驶切闭环时强行从零起步。 */
    s->reference = MOTOR_STARTUP_ENABLE ? s->speed_milli : target_milli;
    s->starting = (MOTOR_STARTUP_ENABLE != 0U);
  }
  if (!s->enabled || ((target_milli > 0) != (s->target > 0)))
  {
    set_output(id, 0);
    s->integral_milli = 0;
    s->pwm_target = 0;
  }
  s->target = target_milli;
  if (!s->starting)
  {
    s->reference = target_milli;
  }
  s->feedforward_milli = speed_feedforward(id, s->reference);
  s->enabled = true;
}

Motor_Result Motor_SetSpeed(Motor_Id id, int32_t target_milli)
{
  uint32_t saved;

  if (!valid(id) || target_milli < -MOTOR_SPEED_TARGET_MAX_MILLI ||
      target_milli > MOTOR_SPEED_TARGET_MAX_MILLI)
  {
    return MOTOR_ERR_PARAM;
  }
  if (!g_ready)
  {
    return MOTOR_ERR_NOT_READY;
  }
  if (target_milli == 0)
  {
    return Motor_Stop(id);
  }
#ifdef MOTOR_SPIN_TEST
  return MOTOR_ERR_PARAM;
#endif

  saved = __get_PRIMASK();
  __disable_irq();
  set_speed_locked((uint8_t)id, target_milli);
#ifdef MOTOR_TUNING_TRACE
  g_motor_trace.count = 0U;
  g_motor_trace.motor = (uint32_t)id;
  g_motor_trace.target = target_milli;
  g_motor_trace.initial_speed = g_speed[id].speed_milli;
  g_motor_trace.trigger_ms = HAL_GetTick();
#endif
  __set_PRIMASK(saved);
  return MOTOR_OK;
}

#ifdef MOTOR_SPIN_TEST
#include "motor_spin_test_config.h"

static int32_t spin_abs(int32_t value) { return value < 0 ? -value : value; }

static int32_t spin_target(uint8_t id, int32_t value)
{
  if (g_spin.info.mode == 0U) { return id == MOTOR_1 ? value : -value; }
  return g_spin.info.mode == id + 1U ? value : 0;
}

static bool spin_selected(uint8_t id)
{
  return g_spin.info.mode == 0U || g_spin.info.mode == id + 1U;
}

static void spin_pair(int32_t value)
{
  /* 同一控制中断内发布两个目标，然后才计算两轮PI。 */
  if (value == 0) { stop_all_locked(); return; }
  for (uint8_t id = 0U; id < MOTOR_COUNT; id++)
  {
    int32_t target = spin_target(id, value);
    if (target == 0) { stop_locked(id); }
    else { set_speed_locked(id, target); }
  }
}

static void spin_capture(void)
{
  spin_pair(g_spin.info.to);
  g_spin.capture_start_ms = HAL_GetTick();
  g_spin.age = g_spin.stable = g_spin.wrong = g_spin.imbalance = 0U;
  g_spin.info.state = MOTOR_SPIN_CAPTURE;
}

static void spin_finish(uint8_t reason)
{
  stop_all_locked();
  g_spin.info.reason = reason;
  g_spin.age = g_spin.stable = 0U;
  g_spin.info.state = MOTOR_SPIN_COAST;
}

static bool spin_guard(int32_t target)
{
  bool wrong = false;
  for (uint8_t id = 0U; id < MOTOR_COUNT; id++)
  {
    int32_t reference = spin_target(id, target);
    wrong |= (g_speed[id].speed_milli < -SPIN_WRONG_SPEED_MILLI && reference > 0) ||
        (g_speed[id].speed_milli > SPIN_WRONG_SPEED_MILLI && reference < 0);
  }
  int32_t tolerance = spin_abs(target) / 5;
  if (tolerance < SPIN_IMBALANCE_MIN_MILLI) { tolerance = SPIN_IMBALANCE_MIN_MILLI; }
  g_spin.wrong = wrong ? (uint16_t)(g_spin.wrong + 1U) : 0U;
  g_spin.imbalance = g_spin.info.mode == 0U &&
      spin_abs(g_speed[0].speed_milli + g_speed[1].speed_milli) > tolerance ?
      (uint16_t)(g_spin.imbalance + 1U) : 0U;
  if (g_spin.wrong >= SPIN_WRONG_TIMEOUT_MS)
  {
    spin_finish(MOTOR_SPIN_WRONG_DIRECTION);
    return false;
  }
  if (g_spin.imbalance >= SPIN_IMBALANCE_TIMEOUT_MS)
  {
    spin_finish(MOTOR_SPIN_IMBALANCE);
    return false;
  }
  return true;
}

static void spin_before_control(void)
{
  bool stopped = true;
  for (uint8_t id = 0U; id < MOTOR_COUNT; id++)
  {
    if (spin_selected(id) && spin_abs(g_speed[id].speed_milli) > SPIN_STOP_SPEED_MILLI) { stopped = false; }
  }
  switch (g_spin.info.state)
  {
    case MOTOR_SPIN_WAIT_STOP:
      g_spin.age++;
      g_spin.stable = stopped ? (uint16_t)(g_spin.stable + 1U) : 0U;
      if (g_spin.stable >= SPIN_STOP_STABLE_MS)
      {
        if (g_spin.info.from == 0) { spin_capture(); }
        else
        {
          spin_pair(g_spin.info.from);
          g_spin.age = g_spin.stable = 0U;
          g_spin.info.state = MOTOR_SPIN_BASELINE;
        }
      }
      else if (g_spin.age >= SPIN_STOP_TIMEOUT_MS) { spin_finish(MOTOR_SPIN_STOP_TIMEOUT); }
      break;
    case MOTOR_SPIN_BASELINE:
    {
      int32_t band = spin_abs(g_spin.info.from) / 20;
      if (band < SPIN_STOP_SPEED_MILLI) { band = SPIN_STOP_SPEED_MILLI; }
      if (!spin_guard(g_spin.info.from)) { break; }
      g_spin.age++;
      bool stable = true;
      for (uint8_t id = 0U; id < MOTOR_COUNT; id++)
      {
        /* 只判定基线，记录与PI反馈仍为原有2 ms速度，不额外滤波。 */
        int32_t average = g_speed[id].display_counts * 1000 /
            (int32_t)(4U * MOTOR_DISPLAY_WINDOW_TICKS);
        if (spin_selected(id) && spin_abs(average - spin_target(id, g_spin.info.from)) > band)
        {
          stable = false;
        }
      }
      g_spin.stable = stable ? (uint16_t)(g_spin.stable + 1U) : 0U;
      if (g_spin.stable >= SPIN_BASE_STABLE_MS) { spin_capture(); }
      else if (g_spin.age >= SPIN_BASE_TIMEOUT_MS) { spin_finish(MOTOR_SPIN_BASE_TIMEOUT); }
      break;
    }
    case MOTOR_SPIN_CAPTURE:
      if (g_spin.age >= g_spin.hold) { spin_finish(MOTOR_SPIN_COMPLETE); }
      else { (void)spin_guard(g_spin.info.to); }
      break;
    case MOTOR_SPIN_COAST:
      g_spin.age++;
      g_spin.stable = stopped ? (uint16_t)(g_spin.stable + 1U) : 0U;
      if (g_spin.stable >= SPIN_STOP_STABLE_MS) { g_spin.info.state = MOTOR_SPIN_READY; }
      else if (g_spin.age >= SPIN_STOP_TIMEOUT_MS)
      {
        if (g_spin.info.reason == MOTOR_SPIN_COMPLETE) { g_spin.info.reason = MOTOR_SPIN_COAST_TIMEOUT; }
        g_spin.info.state = MOTOR_SPIN_READY;
      }
      break;
    default:
      break;
  }
}

static void spin_after_control(void)
{
  if (g_spin.info.state == MOTOR_SPIN_CAPTURE)
  {
    uint16_t index = g_spin.info.count;
    if (index < MOTOR_SPIN_POINTS)
    {
      for (uint8_t id = 0U; id < MOTOR_COUNT; id++)
      {
        g_spin.speed[index][id] = g_speed[id].speed_milli;
        g_spin.pwm[index][id] = g_motor[id].applied;
      }
      g_spin.time[index] = (uint16_t)(HAL_GetTick() - g_spin.capture_start_ms);
      g_spin.info.count = index + 1U;
    }
    g_spin.age++;
  }
}

static Motor_Result spin_start(uint8_t mode, int32_t from, int32_t to, uint32_t hold_ms)
{
  int32_t limit = mode == 0U ? MOTOR_SPIN_MAX_SPEED_MILLI : MOTOR_SPIN_SINGLE_MAX_SPEED_MILLI;
  if (from < -limit || from > limit || to < -limit || to > limit || from == to ||
      (from != 0 && to != 0 && ((from > 0) != (to > 0))) || hold_ms < MOTOR_SPIN_POINTS || hold_ms > 5000U)
  {
    return MOTOR_ERR_PARAM;
  }
  if (!g_ready) { return MOTOR_ERR_NOT_READY; }
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  if (g_spin.info.state != MOTOR_SPIN_IDLE)
  {
    __set_PRIMASK(saved);
    return MOTOR_ERR_BUSY;
  }
  stop_all_locked();
  g_spin.info.sequence++;
  if (g_spin.info.sequence == 0U) { g_spin.info.sequence = 1U; }
  g_spin.info.from = from;
  g_spin.info.to = to;
  g_spin.info.mode = mode;
  g_spin.info.count = 0U;
  g_spin.info.reason = MOTOR_SPIN_COMPLETE;
  for (uint8_t id = 0U; id < MOTOR_COUNT; id++)
  {
    g_spin.info.kp[id] = g_speed[id].kp;
    g_spin.info.ki[id] = g_speed[id].ki;
  }
  g_spin.hold = (uint16_t)hold_ms;
  g_spin.age = g_spin.stable = g_spin.wrong = g_spin.imbalance = 0U;
  g_spin.info.state = MOTOR_SPIN_WAIT_STOP;
  __set_PRIMASK(saved);
  return MOTOR_OK;
}

Motor_Result MotorSpin_Start(int32_t from, int32_t to, uint32_t hold_ms)
{
  return spin_start(0U, from, to, hold_ms);
}

Motor_Result MotorSpin_StartWheel(Motor_Id id, int32_t from, int32_t to, uint32_t hold_ms)
{
  if (!valid(id)) { return MOTOR_ERR_PARAM; }
  return spin_start((uint8_t)id + 1U, from, to, hold_ms);
}

void MotorSpin_GetInfo(MotorSpin_Info *out)
{
  if (out == NULL) { return; }
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  *out = g_spin.info;
  __set_PRIMASK(saved);
}

Motor_Result MotorSpin_BeginRead(void)
{
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  if (g_spin.info.state != MOTOR_SPIN_READY && g_spin.info.state != MOTOR_SPIN_READING &&
      !(g_spin.info.state == MOTOR_SPIN_IDLE && g_spin.info.sequence != 0U))
  {
    __set_PRIMASK(saved);
    return MOTOR_ERR_NOT_READY;
  }
  g_spin.info.state = MOTOR_SPIN_READING;
  __set_PRIMASK(saved);
  return MOTOR_OK;
}

Motor_Result MotorSpin_Read(uint16_t index, MotorSpin_Point *out)
{
  if (out == NULL || index >= g_spin.info.count) { return MOTOR_ERR_PARAM; }
  if (g_spin.info.state != MOTOR_SPIN_READING) { return MOTOR_ERR_NOT_READY; }
  for (uint8_t id = 0U; id < MOTOR_COUNT; id++)
  {
    out->speed[id] = g_spin.speed[index][id];
    out->pwm[id] = g_spin.pwm[index][id];
  }
  out->elapsed_ms = g_spin.time[index];
  return MOTOR_OK;
}

void MotorSpin_Release(void)
{
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  if (g_spin.info.state == MOTOR_SPIN_READING) { g_spin.info.state = MOTOR_SPIN_IDLE; }
  __set_PRIMASK(saved);
}
#endif

Motor_Result Motor_SetStartupAcceleration(int32_t acceleration_mmps2)
{
  if (acceleration_mmps2 < (int32_t)MOTOR_STARTUP_ACCEL_MIN_MMPS2 ||
      acceleration_mmps2 > (int32_t)MOTOR_STARTUP_ACCEL_MAX_MMPS2)
  {
    return MOTOR_ERR_PARAM;
  }
  if (!g_ready)
  {
    return MOTOR_ERR_NOT_READY;
  }
  int32_t step = (int32_t)(((uint32_t)acceleration_mmps2 * 3428U + 50000U) / 100000U);
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
#ifdef MOTOR_SPIN_TEST
  if (g_spin.info.state != MOTOR_SPIN_IDLE)
  {
    __set_PRIMASK(saved);
    return MOTOR_ERR_BUSY;
  }
#endif
  g_startup_accel = (uint32_t)acceleration_mmps2;
  g_startup_step = step;
  __set_PRIMASK(saved);
  return MOTOR_OK;
}

uint32_t Motor_GetStartupAcceleration(void)
{
  return g_startup_accel;
}

Motor_Result Motor_SetSpeedGains(Motor_Id id, int32_t kp_milli, int32_t ki_milli)
{
  uint32_t saved;

  if (!valid(id) || kp_milli < 0 || kp_milli > 1000000 ||
      ki_milli < 0 || ki_milli > 100000000)
  {
    return MOTOR_ERR_PARAM;
  }
  if (!g_ready)
  {
    return MOTOR_ERR_NOT_READY;
  }

  saved = __get_PRIMASK();
  __disable_irq();
#ifdef MOTOR_SPIN_TEST
  if (g_spin.info.state != MOTOR_SPIN_IDLE)
  {
    __set_PRIMASK(saved);
    return MOTOR_ERR_BUSY;
  }
#endif
  g_speed[id].kp = kp_milli;
  g_speed[id].ki = ki_milli;
  /* 调参时匹配当前实际输出，减小比例增益变化造成的PWM跳变。
   * 尚未启用时不植入积分偏置；启用/目标换向会重新清零积分。 */
  g_speed[id].integral_milli = g_speed[id].enabled ? limit_output(
      (int32_t)g_motor[id].applied * 1000 - g_speed[id].feedforward_milli -
      speed_proportional((uint8_t)id, kp_milli, g_speed[id].reference,
          g_speed[id].reference - g_speed[id].speed_milli)) : 0;
  __set_PRIMASK(saved);
  return MOTOR_OK;
}

Motor_Result Motor_GetSpeedSample(Motor_Id id, Motor_SpeedSample *out)
{
  uint32_t saved;

  if (!valid(id) || out == NULL)
  {
    return MOTOR_ERR_PARAM;
  }
  if (!g_ready)
  {
    return MOTOR_ERR_NOT_READY;
  }

  saved = __get_PRIMASK();
  __disable_irq();
  out->total_counts = g_speed[id].total;
  out->speed_milli = g_speed[id].speed_milli;
  out->display_counts = g_speed[id].display_counts;
  out->target_milli = g_speed[id].target;
  out->reference_milli = g_speed[id].reference;
  out->pwm_target = g_speed[id].pwm_target;
  out->enabled = g_speed[id].enabled;
  __set_PRIMASK(saved);
  return MOTOR_OK;
}
