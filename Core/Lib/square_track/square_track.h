#ifndef SQUARE_TRACK_H
#define SQUARE_TRACK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  SQUARE_IDLE = 0,
  SQUARE_LINE,
  SQUARE_TURN,
  SQUARE_FINISH,
  SQUARE_DECEL,
  SQUARE_DONE,
  SQUARE_FAULT
} SquareTrack_State;

typedef enum
{
  SQUARE_ERR_NONE = 0,
  SQUARE_ERR_CANCEL,
  SQUARE_ERR_LIFT,
  SQUARE_ERR_LOST,
  SQUARE_ERR_TURN_TIMEOUT,
  SQUARE_ERR_OVER_TURN,
  SQUARE_ERR_TOTAL_TIMEOUT,
  SQUARE_ERR_CHASSIS
} SquareTrack_Error;

typedef struct
{
  uint32_t elapsed_ms;
  int32_t edge_mm;
  int16_t turn_01deg;
  int16_t err_01mm;
  int16_t dv_mmps;
  int16_t base_mmps;
  uint8_t state;      /* SquareTrack_State */
  uint8_t error;      /* SquareTrack_Error */
  uint8_t target_laps;
  uint8_t corner_cnt;
  uint8_t bitmap;
} SquareTrack_Status;

/* 启动正方形纯灰度循迹：laps = 0 为单弯调试模式，1..5 为正式圈数。 */
bool SquareTrack_Start(uint8_t laps, int32_t cruise_mmps);
/* 立即停止并释放控制权；运行中调用记为 CANCEL，空闲调用无副作用。 */
void SquareTrack_Stop(void);
/* 主循环前台调用，每 5 ms 推进一次状态机。 */
void SquareTrack_Task(void);
/* 是否处于活动运行态（LINE / TURN / FINISH / DECEL）。 */
bool SquareTrack_Active(void);
/* 读取最新状态快照（供串口 scope 5 遥测与调试使用）。 */
void SquareTrack_GetStatus(SquareTrack_Status *out);

/* 在线 RAM 调参（仅非活动态允许修改）：转弯外轮速、内轮速与盲区转角。 */
bool SquareTrack_SetTurnProfile(int32_t outer_mmps, int32_t inner_mmps, int32_t blind_deg);
/* 在线 RAM 调参（仅非活动态允许修改）：触发模式（0丢线/1左黑）、捕线掩码与边长门控。 */
bool SquareTrack_SetTrigger(uint8_t mode, uint8_t capture_mask, int32_t edge_min_mm);

#ifdef __cplusplus
}
#endif

#endif /* SQUARE_TRACK_H */
