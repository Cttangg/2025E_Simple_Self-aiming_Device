#include "chassis.h"
#include "chassis_config.h"
#include "motor.h"

static int32_t g_cmd[MOTOR_COUNT];
static int32_t g_dv;

static int32_t clamp_i32(int32_t value, int32_t lo, int32_t hi)
{
  if (value < lo)
  {
    return lo;
  }
  if (value > hi)
  {
    return hi;
  }
  return value;
}

void Chassis_Reset(void)
{
  g_cmd[MOTOR_1] = 0;
  g_cmd[MOTOR_2] = 0;
  g_dv = 0;
}

int32_t Chassis_Base(int32_t cruise_mmps, int32_t slow_mmps)
{
  int32_t base_min = cruise_mmps < CHASSIS_BASE_MIN_MMPS ? cruise_mmps : CHASSIS_BASE_MIN_MMPS;
  int32_t base = cruise_mmps - slow_mmps;
  return base < base_min ? base_min : base;
}

static bool set_wheel_targets(int32_t base_mmps, int32_t dv)
{
  g_dv = dv;

  int32_t targets[MOTOR_COUNT];
  targets[MOTOR_1] = ((base_mmps + dv) * CHASSIS_MILLI_PER_MMPS_X100) / 100;
  targets[MOTOR_2] = ((base_mmps - dv) * CHASSIS_MILLI_PER_MMPS_X100) / 100;

  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    if (targets[i] != g_cmd[i])
    {
      if (Motor_SetSpeed((Motor_Id)i, targets[i]) != MOTOR_OK)
      {
        Chassis_Stop();
        return false;
      }
      g_cmd[i] = targets[i];
    }
  }
  return true;
}

bool Chassis_Drive(int32_t base_mmps, int32_t dv_mmps)
{
  return Chassis_DriveWithLimits(base_mmps, dv_mmps, CHASSIS_DV_STEP_MMPS, false);
}

bool Chassis_DriveWithLimits(int32_t base_mmps, int32_t dv_mmps, int32_t step_mmps, bool tight)
{
  int32_t wheel_min = tight ? CHASSIS_TIGHT_WHEEL_MIN_MMPS : CHASSIS_WHEEL_MIN_MMPS;
  int32_t lim = clamp_i32(base_mmps - wheel_min, 0, CHASSIS_DV_MAX_MMPS);
  int32_t dv = clamp_i32(dv_mmps, g_dv - step_mmps, g_dv + step_mmps);
  return set_wheel_targets(base_mmps, clamp_i32(dv, -lim, lim));
}

bool Chassis_TurnInPlace(int32_t dv_mmps, int32_t limit_mmps)
{
  if (limit_mmps < 1 || limit_mmps > CHASSIS_TURN_MAX_MMPS)
  {
    return false;
  }
  int32_t dv = clamp_i32(dv_mmps, g_dv - CHASSIS_DV_STEP_MMPS, g_dv + CHASSIS_DV_STEP_MMPS);
  return set_wheel_targets(0, clamp_i32(dv, -limit_mmps, limit_mmps));
}

int32_t Chassis_Dv(void)
{
  return g_dv;
}

void Chassis_Stop(void)
{
  Motor_StopAll();
  Chassis_Reset();
}
