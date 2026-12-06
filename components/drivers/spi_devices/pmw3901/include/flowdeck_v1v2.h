#ifndef FLOWDECKV1V2_H_
#define FLOWDECKV1V2_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint32_t lastPollTick;
  uint32_t lastMotionTick;
  uint8_t  motion;
  uint8_t  squal;
  uint16_t shutter;
  int16_t  deltaX;
  int16_t  deltaY;
} flowdeck_diag_t;

void flowdeck2Init();
bool flowdeck2Test();
void flowdeckGetDiag(flowdeck_diag_t *out);

#endif