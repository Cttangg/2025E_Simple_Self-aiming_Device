#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 以下接口均从前台调用；约定 dv > 0 时左轮(MOTOR_1)更快、右轮(MOTOR_2)更慢，车头右转。 */
void Chassis_Reset(void);
int32_t Chassis_Base(int32_t cruise_mmps, int32_t slow_mmps);
bool Chassis_Drive(int32_t base_mmps, int32_t dv_mmps);
bool Chassis_DriveWithLimits(int32_t base_mmps, int32_t dv_mmps, int32_t step_mmps, bool tight);
/* 原地模式：左轮dv，右轮-dv，允许反向；limit_mmps范围1..CHASSIS_TURN_MAX_MMPS。 */
bool Chassis_TurnInPlace(int32_t dv_mmps, int32_t limit_mmps);
int32_t Chassis_Dv(void);
void Chassis_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_H */
