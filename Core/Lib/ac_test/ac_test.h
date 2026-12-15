#ifndef AC_TEST_H
#define AC_TEST_H

#include "heading_hold.h"
#include "line_track.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  AC_TEST_IDLE = 0,
  AC_TEST_RUNNING,
  AC_TEST_LINE_REACHED,
  AC_TEST_TIMEOUT,
  AC_TEST_FAULT,
  AC_TEST_CANCELLED,
  AC_TEST_CORRECTING,
  AC_TEST_CORRECTED, /* 保留旧遥测编号；现改为中央探头触发后进入循迹。 */
  AC_TEST_TRACKING,
  AC_TEST_TRACK_COMPLETE,
  AC_TEST_CB_APPROACH, /* 10：从 C 或 D 接近首弧。 */
  AC_TEST_CB_TRACKING  /* 11：CB 或 DA 循迹，出弧进入对角线。 */
} AcTest_State;

typedef struct
{
  HeadingHold_Status heading; /* 停机后保留最后一次运行观测。 */
  uint32_t elapsed_ms;
  uint32_t line_elapsed_ms;
  uint32_t correction_elapsed_ms;
  uint32_t probe_arc_ms;
  int32_t probe_yaw_01deg;        /* Q2测试相对出发方向的累计航向，左转为正 */
  int16_t probe_exit_error_01deg; /* wrap(-180度 - 当前累计航向)，仅观测，不控制 */
  int16_t probe_rate_01dps;
  LineTrack_Status probe_line;   /* 停机前最后一拍的循迹/底盘快照 */
  uint8_t bitmap;
  uint8_t state;
} AcTest_Status;

/* 前台接口。启动要求原始及表决灰度均为全白，IMU已校准且连续有效。
 * 成功后接管航向外环；运动中按原有3拍多数表决结果，任意探头见黑即停。
 * 目标角相对本次启动方向，不会先原地旋转；完成仅代表捕线，不代表到达C。 */
bool AcTest_Start(int32_t cruise_mmps, int32_t rel_deg);
/* 两个角度都相对本次出发方向；修正转角达到门槛且PIN1或PIN2见黑后循迹，全白即停。 */
bool AcTest_StartWithCorrection(int32_t cruise_mmps, int32_t rel_deg, int32_t correction_rel_deg);
/* Q2单段探测：AB保持相对0度，表决见黑直接循迹，首次全白停止；不做修正。 */
bool AcTest_StartQ2Probe(int32_t cruise_mmps);
/* 从 C 沿 AB 测 CB→BD→DA，或从 D 沿 CD 测 DA→AC→CB。
 * 两个目标均相对本次起跑方向，出弧不重置零点。 */
typedef enum { ARC_BD_TEST, ARC_BD_FIX, ARC_AC2_FIX } AcTest_ArcRoute;
bool AcTest_StartArc(AcTest_ArcRoute route, int32_t cruise_mmps, int32_t rel_deg,
                     int32_t correction_rel_deg);
/* RAM调参，整数度0..90，0关闭角度门槛；测试运行中拒绝修改，重启恢复配置值。 */
bool AcTest_SetEntryTurnAngle(int32_t angle_deg);
void AcTest_Task(void);
/* 仅解除本测试所有权，供新控制命令接管；调用者负责停机或下发新目标。 */
void AcTest_Release(void);
void AcTest_GetStatus(AcTest_Status *out);

#endif
