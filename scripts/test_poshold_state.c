#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "poshold_state.h"

static poshold_input_t flat_ground_input(void)
{
  poshold_input_t in;
  memset(&in, 0, sizeof(in));
  in.inPosHoldMode = true;
  in.tofAlive = true;
  in.tofValidFresh = false;
  in.tofEkfFresh = true;
  in.tofHeightM = 0.00f;
  in.tofRawMm = -3;
  in.tofRawStatus = 4;
  in.flowAlive = true;
  in.flowMotionFresh = false;
  in.linkAgeMs = 20U;
  return in;
}

int main(void)
{
  poshold_state_t ctx;
  posholdStateInit(&ctx);
  state_t st;
  memset(&st, 0, sizeof(st));
  st.position.x = 1.0f;
  st.position.y = -0.5f;
  st.position.z = 0.00f;

  setpoint_t sp;
  poshold_input_t in = flat_ground_input();

  posholdStateStep(&ctx, &sp, &st, &in, POSHOLD_CMD_NONE, 100U);
  assert(ctx.phase == POSHOLD_PHASE_GROUND && sp.thrust == 0.0f);

  in.tofAlive = false;
  posholdStateStep(&ctx, &sp, &st, &in, POSHOLD_CMD_TAKEOFF, 200U);
  assert(ctx.phase == POSHOLD_PHASE_GROUND && ctx.reason == POSHOLD_REASON_TOF_DEAD);

  in = flat_ground_input();
  posholdStateStep(&ctx, &sp, &st, &in, POSHOLD_CMD_TAKEOFF, 300U);
  assert(ctx.phase == POSHOLD_PHASE_SPINUP && ctx.spinupActive && sp.mode.x == modeDisable);

  posholdStateStep(&ctx, &sp, &st, &in, POSHOLD_CMD_NONE, 620U);
  assert(ctx.phase == POSHOLD_PHASE_TAKEOFF && sp.mode.z == modeAbs && sp.mode.x == modeDisable);

  in.tofValidFresh = true;
  in.tofHeightM = 0.50f;
  in.tofRawMm = 500;
  in.tofRawStatus = 0;
  st.position.z = 0.50f;
  posholdStateStep(&ctx, &sp, &st, &in, POSHOLD_CMD_NONE, 2500U);
  assert(ctx.phase == POSHOLD_PHASE_HOVER && sp.mode.x == modeAbs && sp.mode.y == modeAbs);

  in.tofValidFresh = false;
  posholdStateStep(&ctx, &sp, &st, &in, POSHOLD_CMD_NONE, 2600U);
  assert(ctx.phase == POSHOLD_PHASE_LANDING && ctx.reason == POSHOLD_REASON_TOF_STALE && ctx.landingProtection);

  in.tofEkfFresh = true;
  st.position.z = 0.04f;
  st.velocity.z = 0.0f;
  posholdStateStep(&ctx, &sp, &st, &in, POSHOLD_CMD_NONE, 2700U);
  assert(ctx.phase == POSHOLD_PHASE_LANDING);
  posholdStateStep(&ctx, &sp, &st, &in, POSHOLD_CMD_NONE, 3150U);
  assert(ctx.phase == POSHOLD_PHASE_GROUND && sp.thrust == 0.0f);

  puts("test_poshold_state PASSED");
  return 0;
}
