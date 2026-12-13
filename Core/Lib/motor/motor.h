#ifndef MOTOR_H
#define MOTOR_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef enum { MOTOR_1 = 0, MOTOR_2, MOTOR_COUNT } Motor_Id;
typedef enum { MOTOR_OK = 0, MOTOR_ERR_PARAM = -1, MOTOR_ERR_NOT_READY = -2, MOTOR_ERR_HARDWARE = -3, MOTOR_ERR_BUSY = -4 } Motor_Result;
typedef struct
{
  int64_t total_counts;        /* 原始有符号正交计数，里程不经过滤波。 */
  int32_t speed_milli;         /* 2 ms 滑动均速，单位：0.001 原始脉冲/0.5 ms。 */
  int32_t display_counts;      /* 最近完整 20 ms 的正交计数和，仅用于显示。 */
  int32_t target_milli;
  int32_t reference_milli;     /* PI和前馈实际使用的参考；起步时缓升，target_milli仍为上层请求。 */
  int16_t pwm_target;          /* 位置式PI与分段前馈的总请求，有符号千分比。 */
  uint8_t enabled;
} Motor_SpeedSample;
Motor_Result Motor_Init(void);
/* 设置接口从前台调用；采样、换向和 PI 由 TIM1 统一推进。
 * 非零目标启用位置式PI；零目标关闭并停止。每路独立，目标单位同speed_milli。
 * 正向50..100 mm/s渐入前馈，>=100 mm/s全量；反向只用PI。 */
Motor_Result Motor_SetSpeed(Motor_Id id, int32_t target_milli);
/* Kp为基础比例，超速时按配置平滑增强制动；Kp、Ki均放大1000倍。
 * Ki使用每秒增益，内部按1 ms积分。 */
Motor_Result Motor_SetSpeedGains(Motor_Id id, int32_t kp_milli, int32_t ki_milli);
/* 两轮共用起步加速度，单位mm/s²，范围100..20000；前台设置，仅存RAM。
 * 不启动电机、不重置参考，正在缓升时下一控制拍使用新步长。 */
Motor_Result Motor_SetStartupAcceleration(int32_t acceleration_mmps2);
uint32_t Motor_GetStartupAcceleration(void);
Motor_Result Motor_GetSpeedSample(Motor_Id id, Motor_SpeedSample *sample);
/* 手动输出会关闭该路速度 PI。输出范围 -1000 至 +1000 千分比；正负代表逻辑方向，零仅将 PWM 归零。 */
Motor_Result Motor_SetOutput(Motor_Id id, int16_t permille);
Motor_Result Motor_Stop(Motor_Id id);
void Motor_StopAll(void);
int16_t Motor_GetOutput(Motor_Id id);
/* 当前逻辑方向，+1 正转，-1 反转；停止时保持最近方向。 */
int8_t Motor_GetDirection(Motor_Id id);
/* 调试用：读取硬件原始 CNT；控制和里程统一使用 Motor_GetSpeedSample。 */
Motor_Result Motor_ReadEncoderCount(Motor_Id id, uint16_t *count);
#ifdef __cplusplus
}
#endif
#endif
