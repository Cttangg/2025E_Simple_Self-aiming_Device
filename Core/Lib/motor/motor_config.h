#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H
#define MOTOR_PWM_FREQUENCY_HZ 20000U
/* 正输出对应编码器正向：左后轮DIR低，右后轮DIR高；编码器符号独立保持。 */
#define MOTOR1_FORWARD_DIR_HIGH 0U
#define MOTOR2_FORWARD_DIR_HIGH 1U
/* 反向前先归零 PWM；2 ms 截止时间保证至少等待一个完整毫秒。 */
#define MOTOR_REVERSE_WAIT_MS 2U
/* 每个编码器独立校准计数符号，与 DIR 电平配置无关。 */
#define MOTOR1_ENCODER_SIGN 1
#define MOTOR2_ENCODER_SIGN 1
#define MOTOR_ENCODER_FILTER 4U
#define MOTOR_SAMPLE_HZ 2000U
#define MOTOR_SPEED_WINDOW_TICKS 4U
/* 内环固定1 ms；编码器仍每0.5 ms读取一次。 */
#define MOTOR_CONTROL_HZ 1000U
#ifndef MOTOR_STARTUP_ENABLE
#define MOTOR_STARTUP_ENABLE 1U
#endif
/* 只在关闭PI后重新启用时缓升；步长约6mm/s每1ms，正常运行变速不受限制。
 * 3428/100为每mm/s对应的speed_milli，步长四舍五入后为206。 */
#define MOTOR_STARTUP_ACCEL_MMPS2 6000U
#define MOTOR_STARTUP_ACCEL_MIN_MMPS2 100U
#define MOTOR_STARTUP_ACCEL_MAX_MMPS2 20000U
#define MOTOR_STARTUP_STEP_MILLI ((MOTOR_STARTUP_ACCEL_MMPS2 * 3428U + 50000U) / 100000U)
_Static_assert(MOTOR_STARTUP_ENABLE <= 1U && MOTOR_STARTUP_STEP_MILLI > 0U,
               "Invalid startup ramp");
#define MOTOR_CONTROL_DIVIDER (MOTOR_SAMPLE_HZ / MOTOR_CONTROL_HZ)
#define MOTOR_DISPLAY_WINDOW_TICKS 40U
#define MOTOR_SPEED_TARGET_MAX_MILLI 100000
/* 现场正向500..700 mm/s基准：Kp=100，Ki=1000/s；低速、反向及不同负载待复测。 */
#define MOTOR_SPEED_KP_MILLI 100000
#define MOTOR_SPEED_KI_MILLI 1000000
/* 速度超过目标时渐增比例制动，误差200 mm/s达到各轮增强上限。 */
#define MOTOR_BRAKE_BLEND_SPEED_MILLI 6856
#define MOTOR1_BRAKE_GAIN_EXTRA_PERCENT 100U
#define MOTOR2_BRAKE_GAIN_EXTRA_PERCENT 50U
_Static_assert(MOTOR_BRAKE_BLEND_SPEED_MILLI > 0 &&
               MOTOR_BRAKE_BLEND_SPEED_MILLI <= 100000 &&
               MOTOR1_BRAKE_GAIN_EXTRA_PERCENT <= 100U &&
               MOTOR2_BRAKE_GAIN_EXTRA_PERCENT <= 100U,
               "Invalid braking gain range");
/* 正向悬空标定v1；目标单位0.001脉冲/0.5 ms，50..100 mm/s渐入。 */
#define MOTOR_FF_START_SPEED_MILLI 1714
#define MOTOR_FF_FULL_SPEED_MILLI 3428
#define MOTOR1_FF_SLOPE_Q100000 2232
#define MOTOR1_FF_OFFSET_Q100000 3103733
#define MOTOR2_FF_SLOPE_Q100000 2313
#define MOTOR2_FF_OFFSET_Q100000 4547030
_Static_assert(MOTOR_FF_START_SPEED_MILLI > 0 &&
               MOTOR_FF_FULL_SPEED_MILLI > MOTOR_FF_START_SPEED_MILLI &&
               MOTOR_SPEED_TARGET_MAX_MILLI <= 100000,
               "Invalid feedforward range");
_Static_assert((MOTOR1_ENCODER_SIGN == 1 || MOTOR1_ENCODER_SIGN == -1) &&
               (MOTOR2_ENCODER_SIGN == 1 || MOTOR2_ENCODER_SIGN == -1), "Invalid encoder sign");
_Static_assert(MOTOR_CONTROL_HZ == 1000U &&
               MOTOR_CONTROL_DIVIDER > 0U && MOTOR_CONTROL_DIVIDER <= 255U &&
               MOTOR_SAMPLE_HZ % MOTOR_CONTROL_DIVIDER == 0U &&
               MOTOR_CONTROL_HZ <= 2000U, "Invalid control period");
_Static_assert(MOTOR_SPEED_WINDOW_TICKS > 0U && MOTOR_SPEED_WINDOW_TICKS <= 32U &&
               MOTOR_DISPLAY_WINDOW_TICKS > 0U && MOTOR_DISPLAY_WINDOW_TICKS <= 255U,
               "Invalid encoder windows");
#endif
