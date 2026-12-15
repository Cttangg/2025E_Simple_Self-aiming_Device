#ifndef TRACK_ENTRY_H
#define TRACK_ENTRY_H

#include <stdbool.h>
#include <stdint.h>

#define TRACK_ENTRY_C_MASK 0x06U /* C 点左转，PIN1 或 PIN2 */
#define TRACK_ENTRY_D_MASK 0x60U /* D 点右转，PIN5 或 PIN6 */

/* 沿修正方向转够门槛，且掩码内任一路表决见黑。角度单位0.1度。 */
static inline bool TrackEntry_Ready(int16_t initial, int16_t error, int16_t gate,
                                    uint8_t bitmap, uint8_t mask)
{
  int32_t turn = initial - error;
  if (turn >= 1800) { turn -= 3600; }
  else if (turn < -1800) { turn += 3600; }
  if (initial < 0) { turn = -turn; }
  return (gate == 0 || (initial != 0 && turn >= gate)) &&
         (bitmap & mask) != 0U;
}

#endif
