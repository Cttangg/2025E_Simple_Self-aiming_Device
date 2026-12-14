#ifndef TRACK_ENTRY_H
#define TRACK_ENTRY_H

#include "ac_test_config.h"
#include <stdbool.h>
#include <stdint.h>

/* 同一目标下沿修正方向转够门槛，且当前中间四路见黑。角度单位0.1度。 */
static inline bool TrackEntry_Ready(int16_t initial, int16_t error, int16_t gate, uint8_t bitmap)
{
  int32_t turn = initial - error;
  if (turn >= 1800) { turn -= 3600; }
  else if (turn < -1800) { turn += 3600; }
  if (initial < 0) { turn = -turn; }
  return (gate == 0 || (initial != 0 && turn >= gate)) &&
         (bitmap & AC_TEST_TRACK_ENTRY_MASK) != 0U;
}

#endif
