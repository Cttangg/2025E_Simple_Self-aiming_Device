/* 真实motor模块A/B对照：仅改变缓启动开关，记录相同300mm/s目标的初始输出。 */
#include "motor.h"
#include "motor_port.h"
#include "motor_config.h"
#include <assert.h>
#include <stdio.h>

TIM_TypeDef test_tim = {.PSC = 71, .ARR = 499};
RCC_TypeDef test_rcc;
TIM_HandleTypeDef htim1 = {&test_tim, HAL_TIM_STATE_READY};
static Motor_Binding bindings[2] = {{.encoder_sign = 1}, {.encoder_sign = 1}};
static uint16_t duty[2];
static uint32_t samples;
uint32_t HAL_GetTick(void) { return samples / 2U; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 72000000U; }
void HAL_NVIC_ClearPendingIRQ(int irq) { (void)irq; }
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h) { (void)h; return HAL_OK; }
int MotorPort_Init(void) { return 0; }
uint16_t MotorPort_EncoderCount(uint8_t id) { (void)id; return 0U; }
const Motor_Binding *MotorPort_Binding(uint8_t id) { return &bindings[id]; }
void MotorPort_SetDuty(uint8_t id, uint16_t value) { assert(value <= 1000); duty[id] = value; }
void MotorPort_SetDirection(uint8_t id, uint8_t forward) { (void)id; (void)forward; }
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h);

static void tick(void)
{
  for (unsigned i = 0U; i < 2U; ++i)
  {
    ++samples;
    HAL_TIM_PeriodElapsedCallback(&htim1);
  }
}
static Motor_SpeedSample sample(Motor_Id id)
{
  Motor_SpeedSample out;
  assert(Motor_GetSpeedSample(id, &out) == MOTOR_OK);
  return out;
}
static void rest(void)
{
  Motor_StopAll();
  assert(duty[0] == 0 && duty[1] == 0);
  for (unsigned i = 0U; i < 10U; ++i) tick();
}

int main(int argc, char **argv)
{
  assert(argc == 2);
  FILE *csv = fopen(argv[1], "w");
  assert(csv != NULL);
  fputs("ms,goal,reference_left,reference_right,pwm_left,pwm_right\n", csv);
  assert(Motor_Init() == MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_1, 10284) == MOTOR_OK);
  assert(Motor_SetSpeed(MOTOR_2, 10284) == MOTOR_OK);
  for (unsigned i = 1U; i <= 150U; ++i)
  {
    tick();
    Motor_SpeedSample left = sample(MOTOR_1), right = sample(MOTOR_2);
    assert(left.target_milli == 10284 && right.target_milli == 10284);
    assert(left.reference_milli == right.reference_milli);
    if (MOTOR_STARTUP_ENABLE)
    {
      int32_t expected = (int32_t)(i * MOTOR_STARTUP_STEP_MILLI);
      if (expected > 10284) expected = 10284;
      assert(left.reference_milli == expected);
      if (i == 1U)
      {
        unsigned first_limit = MOTOR_STARTUP_STEP_MILLI / 10U + 2U;
        assert(duty[0] <= first_limit && duty[1] <= first_limit);
      }
    }
    else
    {
      assert(left.reference_milli == 10284);
      if (i == 1U) assert(duty[0] == 1000U && duty[1] == 1000U);
    }
    fprintf(csv, "%u,10284,%ld,%ld,%d,%d\n", i,
        (long)left.reference_milli, (long)right.reference_milli,
        Motor_GetOutput(MOTOR_1), Motor_GetOutput(MOTOR_2));
  }
  fclose(csv);
  assert(sample(MOTOR_1).reference_milli == 10284);
  assert(Motor_SetSpeed(MOTOR_1, 20568) == MOTOR_OK);
  assert(sample(MOTOR_1).reference_milli == 20568); /* 起步结束后变速不再缓升。 */
  rest();
  assert(sample(MOTOR_1).reference_milli == 0 && !sample(MOTOR_1).enabled);

  if (MOTOR_STARTUP_ENABLE)
  {
    assert(Motor_SetSpeed(MOTOR_1, -10284) == MOTOR_OK);
    tick();
    assert(sample(MOTOR_1).reference_milli == -(int32_t)MOTOR_STARTUP_STEP_MILLI);
    assert(Motor_GetOutput(MOTOR_1) < 0 &&
        Motor_GetOutput(MOTOR_1) >= -(int32_t)(MOTOR_STARTUP_STEP_MILLI / 10U + 2U));
    assert(Motor_SetSpeedGains(MOTOR_1, 200000, 1000000) == MOTOR_OK);
    tick();
    assert(Motor_GetOutput(MOTOR_1) < 0 &&
        Motor_GetOutput(MOTOR_1) > -(int32_t)(MOTOR_STARTUP_STEP_MILLI / 2U));
    rest();

    assert(Motor_SetOutput(MOTOR_1, 120) == MOTOR_OK);
    assert(Motor_GetOutput(MOTOR_1) == 120); /* 手动PWM明确不受速度斜坡影响。 */
    assert(Motor_SetSpeed(MOTOR_1, 10284) == MOTOR_OK);
    tick();
    assert(sample(MOTOR_1).reference_milli == 0); /* 原换向/归零等待期间冻结斜坡。 */
    tick();
    assert(sample(MOTOR_1).reference_milli == (int32_t)MOTOR_STARTUP_STEP_MILLI);
    assert(Motor_SetSpeed(MOTOR_1, 20568) == MOTOR_OK);
    assert(sample(MOTOR_1).reference_milli == (int32_t)MOTOR_STARTUP_STEP_MILLI);
    tick();
    assert(sample(MOTOR_1).reference_milli == 2 * (int32_t)MOTOR_STARTUP_STEP_MILLI);
    rest();

    assert(Motor_SetSpeedGains(MOTOR_1, 0, 0) == MOTOR_OK);
    assert(Motor_SetSpeed(MOTOR_1, 20568) == MOTOR_OK);
    tick();
    assert(Motor_GetOutput(MOTOR_1) == 0); /* FF也必须依据缓升参考，不能直接跳到最终值。 */
    for (unsigned i = 0U; i < 40U; ++i) tick();
    assert(Motor_GetOutput(MOTOR_1) > 0 && Motor_GetOutput(MOTOR_1) < 490);
    rest();
  }
  assert(Motor_GetStartupAcceleration() == MOTOR_STARTUP_ACCEL_MMPS2);
  assert(Motor_SetStartupAcceleration(99) == MOTOR_ERR_PARAM);
  assert(Motor_SetStartupAcceleration(20001) == MOTOR_ERR_PARAM);
  assert(Motor_GetStartupAcceleration() == MOTOR_STARTUP_ACCEL_MMPS2);
  if (MOTOR_STARTUP_ENABLE)
  {
    assert(Motor_SetSpeedGains(MOTOR_1, 100000, 1000000) == MOTOR_OK);
    assert(Motor_SetSpeedGains(MOTOR_2, 100000, 1000000) == MOTOR_OK);
    assert(Motor_SetStartupAcceleration(4000) == MOTOR_OK);
    assert(Motor_SetSpeed(MOTOR_1, 10284) == MOTOR_OK);
    assert(Motor_SetSpeed(MOTOR_2, 10284) == MOTOR_OK);
    tick();
    assert(sample(MOTOR_1).reference_milli == 137 && sample(MOTOR_2).reference_milli == 137);
    assert(Motor_SetStartupAcceleration(8000) == MOTOR_OK);
    assert(sample(MOTOR_1).reference_milli == 137); /* 调参本身不改变目标或参考。 */
    tick();
    assert(sample(MOTOR_1).reference_milli == 411 && sample(MOTOR_2).reference_milli == 411);
    rest();

    char path[512];
    assert(snprintf(path, sizeof(path), "%s.accel.csv", argv[1]) < (int)sizeof(path));
    csv = fopen(path, "w");
    assert(csv != NULL);
    fputs("acceleration_mmps2,first_reference,first_pwm_left,first_pwm_right,reference_ready_ms\n", csv);
    const int32_t acceleration[] = {2000, 4000, 6000, 8000, 10000, 20000};
    for (unsigned a = 0U; a < sizeof(acceleration) / sizeof(acceleration[0]); ++a)
    {
      rest();
      assert(Motor_SetStartupAcceleration(acceleration[a]) == MOTOR_OK);
      assert(Motor_GetStartupAcceleration() == (uint32_t)acceleration[a]);
      assert(!sample(MOTOR_1).enabled && duty[0] == 0 && duty[1] == 0);
      assert(Motor_SetSpeed(MOTOR_1, 10284) == MOTOR_OK);
      assert(Motor_SetSpeed(MOTOR_2, 10284) == MOTOR_OK);
      unsigned ms = 0U;
      int32_t first_ref = 0;
      int16_t first_left = 0, first_right = 0;
      int32_t step = (acceleration[a] * 3428 + 50000) / 100000;
      do
      {
        tick();
        ++ms;
        int32_t expected = (int32_t)ms * step;
        if (expected > 10284) expected = 10284;
        assert(sample(MOTOR_1).reference_milli == expected);
        assert(sample(MOTOR_2).reference_milli == expected);
        if (ms == 1U)
        {
          first_ref = expected;
          first_left = Motor_GetOutput(MOTOR_1);
          first_right = Motor_GetOutput(MOTOR_2);
        }
        assert(ms <= 150U);
      } while (sample(MOTOR_1).reference_milli != 10284);
      fprintf(csv, "%ld,%ld,%d,%d,%u\n", (long)acceleration[a], (long)first_ref,
          first_left, first_right, ms);
    }
    fclose(csv);
    assert(Motor_SetStartupAcceleration(100) == MOTOR_OK);
    assert(Motor_SetSpeed(MOTOR_1, 20568) == MOTOR_OK);
    assert(sample(MOTOR_1).reference_milli == 20568); /* 已运行时改加速度不限制普通变速。 */
    rest();
    assert(Motor_SetStartupAcceleration(MOTOR_STARTUP_ACCEL_MMPS2) == MOTOR_OK);
  }
  printf("PASS: startup=%u, dual targets, reference/FF, immediate stop and online acceleration\n", MOTOR_STARTUP_ENABLE);
  return 0;
}
