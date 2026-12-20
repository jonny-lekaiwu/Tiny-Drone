#include <math.h>
#include <string.h>

#include "poshold_state.h"

/* Tuned constants for Tiny-Drone POSHOLD & ALTHOLD (PX4 takeoff/land state design + 1:1 Crazyflie hover). */
#define POSHOLD_TAKEOFF_HEIGHT_M          0.50f
#define ALTHOLD_BARO_TAKEOFF_HEIGHT_M     0.60f
#define POSHOLD_MAX_HEIGHT_M              1.50f
#define ALTHOLD_TOF_ONLY_MAX_HEIGHT_M     1.80f
#define ALTHOLD_TOF_ONLY_SLOWDOWN_M       1.50f
#define ALTHOLD_BARO_MAX_HEIGHT_M         3.50f
#define ALTHOLD_BARO_SLOWDOWN_M           3.10f
#define POSHOLD_GROUND_TOF_MIN_M          0.00f
#define POSHOLD_GROUND_TOF_MAX_M          0.45f
#define POSHOLD_CLEAR_FLOOR_Z_M           0.020f
#define POSHOLD_CLEAR_FLOOR_RAW_MM        20
#define POSHOLD_AIRBORNE_DELTA_Z_M        0.08f
#define POSHOLD_NEAR_GROUND_Z_M           0.18f
#define ALTHOLD_BARO_NEAR_GROUND_Z_M      0.38f
#define POSHOLD_TOUCHDOWN_Z_M             0.075f
#define POSHOLD_TOUCHDOWN_VZ_MAX_MS       0.08f
#define POSHOLD_MAX_GROUND_TILT_DEG       12.0f
#define POSHOLD_MAX_SPINUP_TILT_DEG       15.0f
#define POSHOLD_MAX_LANDING_TILT_DEG      22.0f

#define POSHOLD_SPINUP_DURATION_MS        300U
#define POSHOLD_SPINUP_THRUST_START       6000.0f
#define POSHOLD_SPINUP_THRUST_END         18000.0f

#define POSHOLD_MOTOR_CHECK_TOTAL_MS      1560U
#define POSHOLD_ARM_IDLE_DURATION_MS      6500U
#define POSHOLD_ARM_IDLE_PULSE_MS         45U
#define POSHOLD_ARM_IDLE_PULSE_THRUST     14500.0f
#define POSHOLD_ARM_IDLE_THRUST           7800.0f
#define POSHOLD_ARM_IDLE_WARM_TAKEOFF_MS  120U
#define POSHOLD_ARM_IDLE_ABORT_STICK      (-0.25f)
#define POSHOLD_SPINUP_ABORT_STICK        (-0.35f)
#define POSHOLD_TAKEOFF_ABORT_STICK       (-0.55f)
#define POSHOLD_TAKEOFF_ABORT_CUTOFF_Z_M  0.25f
#define POSHOLD_NO_LIFT_FAULT_CONFIRM_MS  550U

#define POSHOLD_TAKEOFF_SPEED_MS          0.22f
#define POSHOLD_TAKEOFF_CAPTURE_BAND_M    0.045f
#define POSHOLD_TAKEOFF_TIMEOUT_MS        4800U
#define POSHOLD_TAKEOFF_SETTLE_MS         4200U
#define POSHOLD_TAKEOFF_UNWEIGHT_MAX_MS   360U
#define POSHOLD_TAKEOFF_FLARE_DECEL_MS2   0.16f
#define POSHOLD_TAKEOFF_DONE_ERR_M        0.045f
#define ALTHOLD_BARO_TAKEOFF_DONE_ERR_M   0.075f

#define POSHOLD_CLIMB_RATE_MAX_MS         0.35f
#define ALTHOLD_BARO_CLIMB_RATE_MAX_MS    0.30f
#define POSHOLD_DESCENT_RATE_MAX_MS       0.16f
#define ALTHOLD_BARO_DESCENT_RATE_MAX_MS  0.15f
#define POSHOLD_LAND_SPEED_MS             0.14f
#define ALTHOLD_HIGH_LAND_SPEED_MS        0.22f
#define ALTHOLD_BARO_LAND_SPEED_MS        0.14f
#define ALTHOLD_BARO_FLARE_SPEED_MS       0.095f
#define POSHOLD_LAND_FLARE_START_Z_M      0.18f
#define POSHOLD_LAND_FLARE_END_Z_M        0.08f
#define POSHOLD_LAND_FLARE_MIN_SPEED_MS   0.110f
#define POSHOLD_LAND_GROUND_BIAS_VZ_MS    0.125f
#define POSHOLD_LAND_XY_ABS_MIN_Z_M       0.036f
#define POSHOLD_LAND_XY_VEL_MIN_Z_M       0.024f
#define POSHOLD_LAND_XY_VEL_MIN_RAW_MM    24
#define POSHOLD_SPOOL_DOWN_Z_M            0.038f
#define POSHOLD_SPOOL_DOWN_TOF_M          0.035f
#define POSHOLD_SPOOL_DOWN_RAW_MM         35
#define POSHOLD_TOUCHDOWN_VZ_MIN_MS       (-0.24f)
#define POSHOLD_XY_VEL_MAX_MS             0.42f
#define POSHOLD_XY_ACCEL_MAX_MS2          1.00f
#define POSHOLD_XY_BRAKE_ACCEL_MS2        1.70f
#define POSHOLD_XY_REF_LEASH_M            0.18f
#define POSHOLD_HOVER_STICK_RAMP_S        0.35f

#define POSHOLD_Z_DEADZONE                0.10f
#define POSHOLD_XY_DEADZONE               0.10f
#define ALTHOLD_STICK_INPUT_MAX_DEG       15.0f
#define ALTHOLD_STICK_OUTPUT_MAX_DEG      8.5f
#define ALTHOLD_STICK_DEADZONE_DEG        0.35f
#define POSHOLD_YAW_DEADZONE_DPS          9.0f
#define POSHOLD_YAW_CROSS_AXIS_DZ_DPS     18.0f
#define POSHOLD_YAW_RATE_MAX_DPS          90.0f
#define POSHOLD_LAND_STICK_THRESHOLD      (-0.25f)
#define POSHOLD_LAND_STICK_CONFIRM_MS     300U
#define ALTHOLD_BARO_LAND_STICK_MS        380U
#define POSHOLD_TOUCHDOWN_CONFIRM_MS      120U
#define ALTHOLD_BARO_TOUCHDOWN_CONFIRM_MS 130U
#define POSHOLD_TOF_STALE_LAND_MS         3000U
#define ALTHOLD_TOF_OOR_LAND_MS           3200U
#define POSHOLD_LAND_SAFETY_TIMEOUT_MS    15000U
#define ALTHOLD_LAND_SAFETY_TIMEOUT_MS    28000U
#define POSHOLD_XY_BRAKE_MIN_MS           220U
#define POSHOLD_XY_BRAKE_SETTLE_MS        100U
#define POSHOLD_XY_BRAKE_MAX_MS           1400U
#define POSHOLD_XY_BRAKE_SPEED_MS         0.08f
#define POSHOLD_XY_BRAKE_TILT_DEG         2.2f

#define POSHOLD_LINK_STABILIZE_MS         500U
#define POSHOLD_LINK_SHUTDOWN_MS          1000U
#define POSHOLD_SPINUP_LINK_GRACE_MS      250U
#define POSHOLD_TAKEOFF_RETRY_WINDOW_MS   600U

/* Mirror alt_sensor_cfg_t ordinals without coupling headers. */
#define ALT_CFG_NONE      0U
#define ALT_CFG_BARO_ONLY 1U
#define ALT_CFG_TOF_ONLY  2U
#define ALT_CFG_BARO_TOF  3U

static float clampf(float v, float lo, float hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static float shapeAltHoldTiltDeg(float rawDeg)
{
  if (!isfinite(rawDeg)) {
    return 0.0f;
  }
  const float mag = fabsf(rawDeg);
  if (mag <= ALTHOLD_STICK_DEADZONE_DEG) {
    return 0.0f;
  }
  const float sign = (rawDeg >= 0.0f) ? 1.0f : -1.0f;
  const float u = clampf((mag - ALTHOLD_STICK_DEADZONE_DEG) /
                             (ALTHOLD_STICK_INPUT_MAX_DEG - ALTHOLD_STICK_DEADZONE_DEG),
                         0.0f, 1.0f);
  /* Gentle indoor expo for ALTHOLD (no optical-flow braking):
   * 25% stick -> ~1.1 deg, 50% -> ~3.0 deg, 75% -> ~5.4 deg, 100% -> 8.5 deg. */
  return sign * (0.45f * u + 0.55f * u * u) * ALTHOLD_STICK_OUTPUT_MAX_DEG;
}

static void zeroSetpoint(setpoint_t *setpoint)
{
  memset(setpoint, 0, sizeof(*setpoint));
  setpoint->mode.x = modeDisable;
  setpoint->mode.y = modeDisable;
  setpoint->mode.z = modeDisable;
  setpoint->mode.roll = modeDisable;
  setpoint->mode.pitch = modeDisable;
  setpoint->mode.yaw = modeDisable;
  setpoint->thrust = 0.0f;
}

static void clearGroundIdle(poshold_state_t *ctx)
{
  ctx->pendingArmIdleUntilMs = 0U;
  ctx->armedIdleStartMs = 0U;
  ctx->armedIdleRemainMs = 0U;
  ctx->propTestSpinMs = 0U;
  ctx->armedIdleActive = false;
  ctx->propTestActive = false;
}

static void enterPhase(poshold_state_t *ctx,
                       poshold_phase_t phase,
                       poshold_reason_t reason,
                       uint32_t nowMs)
{
  ctx->phase = phase;
  ctx->reason = reason;
  ctx->phaseStartMs = nowMs;
  ctx->touchdownStartMs = 0U;
  ctx->nearGroundDescendStartMs = 0U;
  ctx->tofOorStartMs = 0U;
  ctx->xyBrakeStartMs = 0U;
  ctx->xyBrakeCalmStartMs = 0U;
  ctx->pendingTakeoffUntilMs = 0U;
  ctx->highThrustNoLiftStartMs = 0U;
  clearGroundIdle(ctx);
  ctx->spinupActive = (phase == POSHOLD_PHASE_SPINUP);
  ctx->landingProtection = (phase == POSHOLD_PHASE_LANDING);
  ctx->touchdownSpoolActive = false;
  ctx->landingVelModeLatch = false;
  if (phase != POSHOLD_PHASE_TAKEOFF) {
    ctx->takeoffUnweighted = false;
  }
  ctx->cmdVxBody = 0.0f;
  ctx->cmdVyBody = 0.0f;
  ctx->hoverEntryStickRamp = 0.0f;

  if (phase == POSHOLD_PHASE_GROUND || phase == POSHOLD_PHASE_ESTOP) {
    ctx->xyLocked = false;
    ctx->xyMoving = false;
    ctx->xyBraking = false;
    ctx->xyLockStartMs = 0U;
  }
}

static void latchCurrentXYForLanding(poshold_state_t *ctx, const state_t *state)
{
  if (isfinite(state->position.x) && isfinite(state->position.y)) {
    ctx->holdX = state->position.x;
    ctx->holdY = state->position.y;
    ctx->xyLocked = true;
  }
  ctx->xyMoving = false;
  ctx->xyBraking = false;
  ctx->xyBrakeStartMs = 0U;
  ctx->xyBrakeCalmStartMs = 0U;
}

static float getModeMaxHeightM(const poshold_input_t *input)
{
  if (input->inPosHoldMode) {
    return POSHOLD_MAX_HEIGHT_M;
  }
  if (input->altSensorCfg == ALT_CFG_TOF_ONLY) {
    return ALTHOLD_TOF_ONLY_MAX_HEIGHT_M;
  }
  return ALTHOLD_BARO_MAX_HEIGHT_M;
}

static float getModeTakeoffDeltaM(const poshold_input_t *input)
{
  if (!input->inPosHoldMode && input->altSensorCfg == ALT_CFG_BARO_ONLY) {
    return ALTHOLD_BARO_TAKEOFF_HEIGHT_M;
  }
  return POSHOLD_TAKEOFF_HEIGHT_M;
}

static poshold_reason_t checkPreTakeoffInterlocks(const state_t *state,
                                                  const poshold_input_t *input)
{
  if (!input->inPosHoldMode && !input->inAltHoldMode) {
    return POSHOLD_REASON_WRONG_MODE;
  }
  if (input->tumbled) {
    return POSHOLD_REASON_TUMBLED;
  }
  if (input->motorsLocked) {
    return POSHOLD_REASON_MOTORS_LOCKED;
  }
  if (input->batteryCritical) {
    return POSHOLD_REASON_LOW_BATTERY;
  }
  if (!isfinite(state->attitude.roll) || !isfinite(state->attitude.pitch) ||
      fabsf(state->attitude.roll) > POSHOLD_MAX_GROUND_TILT_DEG ||
      fabsf(state->attitude.pitch) > POSHOLD_MAX_GROUND_TILT_DEG) {
    return POSHOLD_REASON_TILT_EXCESSIVE;
  }

  if (input->inPosHoldMode) {
    if (!input->tofAlive) {
      return POSHOLD_REASON_TOF_DEAD;
    }
    if (!input->tofEkfFresh || !isfinite(input->tofHeightM)) {
      return POSHOLD_REASON_TOF_STALE;
    }
    if (input->tofHeightM < POSHOLD_GROUND_TOF_MIN_M) {
      return POSHOLD_REASON_TOF_STALE;
    }
    if (input->tofHeightM > POSHOLD_GROUND_TOF_MAX_M) {
      return POSHOLD_REASON_TOF_TOO_HIGH;
    }
    if (!input->flowAlive) {
      return POSHOLD_REASON_FLOW_STALE;
    }
    return POSHOLD_REASON_NONE;
  }

  /* ALTHOLD_MODE sensor-specific pre-takeoff checks (Baro-only, ToF-only, Baro+ToF). */
  if (input->altSensorCfg == ALT_CFG_TOF_ONLY) {
    if (!input->tofAlive) {
      return POSHOLD_REASON_TOF_DEAD;
    }
    if (!input->altEstReady || !input->tofEkfFresh || !isfinite(input->tofHeightM)) {
      return POSHOLD_REASON_TOF_STALE;
    }
    if (input->tofHeightM < POSHOLD_GROUND_TOF_MIN_M) {
      return POSHOLD_REASON_TOF_STALE;
    }
    if (input->tofHeightM > POSHOLD_GROUND_TOF_MAX_M) {
      return POSHOLD_REASON_TOF_TOO_HIGH;
    }
    return POSHOLD_REASON_NONE;
  }

  if (input->altSensorCfg == ALT_CFG_BARO_TOF) {
    if (!input->tofAlive) {
      return POSHOLD_REASON_TOF_DEAD;
    }
    if (!input->altEstReady || !input->tofEkfFresh || !isfinite(input->tofHeightM)) {
      return POSHOLD_REASON_TOF_STALE;
    }
    if (input->tofHeightM > POSHOLD_GROUND_TOF_MAX_M) {
      return POSHOLD_REASON_TOF_TOO_HIGH;
    }
    return POSHOLD_REASON_NONE;
  }

  /* ALT_CFG_BARO_ONLY */
  if (!input->altEstReady) {
    return POSHOLD_REASON_BARO_NOT_READY;
  }
  return POSHOLD_REASON_NONE;
}

void posholdStateInit(poshold_state_t *ctx)
{
  memset(ctx, 0, sizeof(*ctx));
  ctx->phase = POSHOLD_PHASE_GROUND;
  ctx->reason = POSHOLD_REASON_NONE;
}

void posholdStateStep(poshold_state_t *ctx,
                      setpoint_t *setpoint,
                      const state_t *state,
                      const poshold_input_t *input,
                      poshold_cmd_t cmd,
                      uint32_t nowMs)
{
  zeroSetpoint(setpoint);

  float dt = 0.0f;
  if (ctx->lastUpdateMs != 0U && nowMs >= ctx->lastUpdateMs) {
    uint32_t deltaMs = nowMs - ctx->lastUpdateMs;
    if (deltaMs > 100U) {
      deltaMs = 100U;
    }
    dt = (float)deltaMs * 0.001f;
  }
  ctx->lastUpdateMs = nowMs;

  if (cmd == POSHOLD_CMD_ESTOP || input->tumbled || input->motorsLocked) {
    poshold_reason_t r = (cmd == POSHOLD_CMD_ESTOP) ? POSHOLD_REASON_ESTOP :
                         (input->tumbled ? POSHOLD_REASON_TUMBLED : POSHOLD_REASON_MOTORS_LOCKED);
    if (ctx->phase == POSHOLD_PHASE_ESTOP &&
        ctx->reason == POSHOLD_REASON_PROP_MOTOR_FAULT &&
        cmd != POSHOLD_CMD_ESTOP) {
      r = POSHOLD_REASON_PROP_MOTOR_FAULT;
    }
    enterPhase(ctx, POSHOLD_PHASE_ESTOP, r, nowMs);
    return;
  }

  const bool isAltHold = (!input->inPosHoldMode && input->inAltHoldMode);
  const bool isStabilize = (!input->inPosHoldMode && !input->inAltHoldMode && input->inStabilizeMode);
  if (!input->inPosHoldMode && !input->inAltHoldMode && !input->inStabilizeMode) {
    enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_WRONG_MODE, nowMs);
    return;
  }

  if (ctx->phase == POSHOLD_PHASE_ESTOP) {
    if (cmd == POSHOLD_CMD_CLEAR_ESTOP) {
      enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_NONE, nowMs);
    }
    return;
  }

  const bool linkStabilize = (input->linkAgeMs > POSHOLD_LINK_STABILIZE_MS);
  const bool linkLost = (input->linkAgeMs > POSHOLD_LINK_SHUTDOWN_MS);
  if (linkLost) {
    if (ctx->phase == POSHOLD_PHASE_SPINUP &&
        (nowMs - ctx->phaseStartMs) >= POSHOLD_SPINUP_LINK_GRACE_MS) {
      enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_LINK_LOST, nowMs);
      return;
    }
    if (ctx->phase == POSHOLD_PHASE_TAKEOFF || ctx->phase == POSHOLD_PHASE_HOVER) {
      ctx->targetZ = state->position.z;
      latchCurrentXYForLanding(ctx, state);
      enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_LINK_LOST, nowMs);
    }
  }

  if (input->batteryCritical &&
      (ctx->phase == POSHOLD_PHASE_SPINUP ||
       ctx->phase == POSHOLD_PHASE_TAKEOFF ||
       ctx->phase == POSHOLD_PHASE_HOVER)) {
    if (ctx->phase == POSHOLD_PHASE_SPINUP) {
      enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_LOW_BATTERY, nowMs);
      return;
    }
    ctx->targetZ = state->position.z;
    latchCurrentXYForLanding(ctx, state);
    enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_LOW_BATTERY, nowMs);
  }

  if (cmd == POSHOLD_CMD_LAND) {
    ctx->pendingTakeoffUntilMs = 0U;
    ctx->pendingArmIdleUntilMs = 0U;
    if (ctx->phase == POSHOLD_PHASE_GROUND && ctx->armedIdleActive) {
      clearGroundIdle(ctx);
      return;
    }
    if (ctx->phase == POSHOLD_PHASE_SPINUP) {
      enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_MANUAL_LAND, nowMs);
      return;
    }
    if (ctx->phase == POSHOLD_PHASE_TAKEOFF || ctx->phase == POSHOLD_PHASE_HOVER) {
      ctx->targetZ = state->position.z;
      latchCurrentXYForLanding(ctx, state);
      enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_MANUAL_LAND, nowMs);
    }
  }

  float climbNorm = linkStabilize ? 0.0f : clampf(input->climbNorm, -1.0f, 1.0f);
  float bodyVxNorm = linkStabilize ? 0.0f : clampf(input->bodyVxNorm, -1.0f, 1.0f);
  float bodyVyNorm = linkStabilize ? 0.0f : clampf(input->bodyVyNorm, -1.0f, 1.0f);
  float rollDegCmd = linkStabilize ? 0.0f :
      (isAltHold ? shapeAltHoldTiltDeg(input->rollDegCmd)
                 : (isfinite(input->rollDegCmd) ? clampf(input->rollDegCmd, -15.0f, 15.0f) : 0.0f));
  float pitchDegCmd = linkStabilize ? 0.0f :
      (isAltHold ? shapeAltHoldTiltDeg(input->pitchDegCmd)
                 : (isfinite(input->pitchDegCmd) ? clampf(input->pitchDegCmd, -15.0f, 15.0f) : 0.0f));
  float yawRateDegS = 0.0f;
  if (ctx->phase == POSHOLD_PHASE_HOVER && !linkStabilize && isfinite(input->yawRateDegS)) {
    const float rawYaw = clampf(input->yawRateDegS, -POSHOLD_YAW_RATE_MAX_DPS, POSHOLD_YAW_RATE_MAX_DPS);
    const float yawDz = (fabsf(climbNorm) > 0.12f) ? POSHOLD_YAW_CROSS_AXIS_DZ_DPS : POSHOLD_YAW_DEADZONE_DPS;
    if (fabsf(rawYaw) > yawDz) {
      const float signY = (rawYaw >= 0.0f) ? 1.0f : -1.0f;
      yawRateDegS = signY * ((fabsf(rawYaw) - yawDz) / (POSHOLD_YAW_RATE_MAX_DPS - yawDz)) * POSHOLD_YAW_RATE_MAX_DPS;
    }
  }

  const float maxHeightM = getModeMaxHeightM(input);
  const float takeoffDeltaM = getModeTakeoffDeltaM(input);

  switch (ctx->phase) {
    case POSHOLD_PHASE_GROUND: {
      ctx->spinupActive = false;
      ctx->propTestActive = false;
      ctx->landingProtection = false;
      ctx->touchdownSpoolActive = false;

      if (cmd == POSHOLD_CMD_ARM_IDLE) {
        if (ctx->armedIdleActive || ctx->pendingArmIdleUntilMs != 0U) {
          clearGroundIdle(ctx);
          return;
        }
        ctx->pendingArmIdleUntilMs = nowMs + POSHOLD_TAKEOFF_RETRY_WINDOW_MS;
        if (ctx->pendingArmIdleUntilMs == 0U) {
          ctx->pendingArmIdleUntilMs = 1U;
        }
      }

      if (!ctx->armedIdleActive && ctx->pendingArmIdleUntilMs != 0U &&
          cmd != POSHOLD_CMD_TAKEOFF && ctx->pendingTakeoffUntilMs == 0U) {
        const bool tiltBad =
            !isfinite(state->attitude.roll) || !isfinite(state->attitude.pitch) ||
            fabsf(state->attitude.roll) > POSHOLD_MAX_GROUND_TILT_DEG ||
            fabsf(state->attitude.pitch) > POSHOLD_MAX_GROUND_TILT_DEG;
        if (input->batteryCritical) {
          ctx->reason = POSHOLD_REASON_LOW_BATTERY;
          clearGroundIdle(ctx);
          return;
        }
        if (tiltBad) {
          ctx->reason = POSHOLD_REASON_TILT_EXCESSIVE;
          clearGroundIdle(ctx);
          return;
        }
        if (input->linkAgeMs <= POSHOLD_LINK_STABILIZE_MS) {
          ctx->pendingArmIdleUntilMs = 0U;
          ctx->armedIdleActive = true;
          ctx->armedIdleStartMs = nowMs;
          ctx->armedIdleRemainMs = POSHOLD_ARM_IDLE_DURATION_MS;
          ctx->propTestSpinMs = 0U;
          ctx->reason = POSHOLD_REASON_NONE;
        } else if (nowMs >= ctx->pendingArmIdleUntilMs) {
          ctx->reason = POSHOLD_REASON_LINK_LOST;
          clearGroundIdle(ctx);
          return;
        }
      }

      if (ctx->armedIdleActive) {
        const bool tiltBad =
            !isfinite(state->attitude.roll) || !isfinite(state->attitude.pitch) ||
            fabsf(state->attitude.roll) > POSHOLD_MAX_GROUND_TILT_DEG ||
            fabsf(state->attitude.pitch) > POSHOLD_MAX_GROUND_TILT_DEG;
        if (input->batteryCritical) {
          clearGroundIdle(ctx);
          ctx->reason = POSHOLD_REASON_LOW_BATTERY;
          return;
        }
        if (tiltBad) {
          clearGroundIdle(ctx);
          ctx->reason = POSHOLD_REASON_TILT_EXCESSIVE;
          return;
        }
        if (input->linkAgeMs > POSHOLD_LINK_STABILIZE_MS) {
          clearGroundIdle(ctx);
          ctx->reason = POSHOLD_REASON_LINK_LOST;
          return;
        }
        if (climbNorm <= POSHOLD_ARM_IDLE_ABORT_STICK) {
          clearGroundIdle(ctx);
          ctx->pendingTakeoffUntilMs = 0U;
          return;
        }
        const uint32_t idleElapsed =
            (nowMs >= ctx->armedIdleStartMs) ? (nowMs - ctx->armedIdleStartMs) : 0U;
        ctx->propTestSpinMs = idleElapsed;
        ctx->propTestActive = (idleElapsed < POSHOLD_MOTOR_CHECK_TOTAL_MS);
        if (idleElapsed >= POSHOLD_ARM_IDLE_DURATION_MS &&
            cmd != POSHOLD_CMD_TAKEOFF && ctx->pendingTakeoffUntilMs == 0U) {
          clearGroundIdle(ctx);
          return;
        }
        ctx->armedIdleRemainMs =
            (idleElapsed < POSHOLD_ARM_IDLE_DURATION_MS)
                ? (POSHOLD_ARM_IDLE_DURATION_MS - idleElapsed)
                : 0U;
      }

      if (cmd == POSHOLD_CMD_TAKEOFF && !isStabilize) {
        ctx->pendingArmIdleUntilMs = 0U;
        ctx->pendingTakeoffUntilMs = nowMs + POSHOLD_TAKEOFF_RETRY_WINDOW_MS;
        if (ctx->pendingTakeoffUntilMs == 0U) {
          ctx->pendingTakeoffUntilMs = 1U;
        }
      }
      if (ctx->pendingTakeoffUntilMs != 0U) {
        poshold_reason_t block = checkPreTakeoffInterlocks(state, input);
        const bool hardBlock =
            (block == POSHOLD_REASON_WRONG_MODE ||
             block == POSHOLD_REASON_TUMBLED ||
             block == POSHOLD_REASON_MOTORS_LOCKED ||
             block == POSHOLD_REASON_LOW_BATTERY ||
             block == POSHOLD_REASON_TILT_EXCESSIVE ||
             block == POSHOLD_REASON_TOF_DEAD ||
             block == POSHOLD_REASON_TOF_TOO_HIGH);
        if (hardBlock) {
          clearGroundIdle(ctx);
          ctx->reason = block;
          ctx->pendingTakeoffUntilMs = 0U;
          return;
        }
        const bool linkReady = (input->linkAgeMs <= POSHOLD_LINK_STABILIZE_MS);
        if (block != POSHOLD_REASON_NONE || !linkReady) {
          if (nowMs >= ctx->pendingTakeoffUntilMs) {
            clearGroundIdle(ctx);
            ctx->reason = (block != POSHOLD_REASON_NONE)
                              ? block
                              : POSHOLD_REASON_LINK_LOST;
            ctx->pendingTakeoffUntilMs = 0U;
            return;
          }
        } else {
          const bool warmIdleTakeoff =
              ctx->armedIdleActive &&
              (ctx->propTestSpinMs >= (POSHOLD_MOTOR_CHECK_TOTAL_MS + POSHOLD_ARM_IDLE_WARM_TAKEOFF_MS));
          ctx->pendingTakeoffUntilMs = 0U;
          ctx->groundZ = isfinite(state->position.z) ? fmaxf(0.0f, state->position.z) : 0.0f;
          ctx->takeoffTargetZ = clampf(ctx->groundZ + takeoffDeltaM,
                                       0.40f, maxHeightM);
          ctx->targetZ = ctx->groundZ;
          ctx->xyLocked = false;
          ctx->xyMoving = false;
          ctx->xyBraking = false;
          ctx->takeoffUnweighted = false;
          ctx->xyLockStartMs = 0U;
          if (warmIdleTakeoff) {
            ctx->holdX = 0.0f;
            ctx->holdY = 0.0f;
            enterPhase(ctx, POSHOLD_PHASE_TAKEOFF, POSHOLD_REASON_NONE, nowMs);
            setpoint->mode.z = modeAbs;
            setpoint->position.z = ctx->targetZ;
            setpoint->velocity.z = 0.08f;
            setpoint->mode.x = modeDisable;
            setpoint->mode.y = modeDisable;
            setpoint->mode.roll = modeAbs;
            setpoint->mode.pitch = modeAbs;
            setpoint->attitude.roll = 0.0f;
            setpoint->attitude.pitch = 0.0f;
            setpoint->mode.yaw = modeVelocity;
            setpoint->attitudeRate.yaw = 0.0f;
            return;
          }
          ctx->holdX = state->position.x;
          ctx->holdY = state->position.y;
          enterPhase(ctx, POSHOLD_PHASE_SPINUP, POSHOLD_REASON_NONE, nowMs);
          setpoint->mode.z = modeDisable;
          setpoint->mode.x = modeDisable;
          setpoint->mode.y = modeDisable;
          setpoint->mode.roll = modeAbs;
          setpoint->mode.pitch = modeAbs;
          setpoint->mode.yaw = modeVelocity;
          setpoint->attitudeRate.yaw = 0.0f;
          setpoint->thrust = POSHOLD_SPINUP_THRUST_START;
          return;
        }
      }

      if (ctx->armedIdleActive) {
        const uint32_t idleElapsed =
            (nowMs >= ctx->armedIdleStartMs) ? (nowMs - ctx->armedIdleStartMs) : 0U;
        ctx->propTestActive = (idleElapsed < POSHOLD_MOTOR_CHECK_TOTAL_MS);
        setpoint->mode.z = modeDisable;
        setpoint->mode.x = modeDisable;
        setpoint->mode.y = modeDisable;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
        setpoint->mode.yaw = modeVelocity;
        setpoint->attitudeRate.yaw = 0.0f;
        if (idleElapsed < POSHOLD_MOTOR_CHECK_TOTAL_MS) {
          setpoint->thrust = POSHOLD_ARM_IDLE_THRUST;
        } else {
          const uint32_t syncIdleMs = idleElapsed - POSHOLD_MOTOR_CHECK_TOTAL_MS;
          setpoint->thrust = (syncIdleMs < POSHOLD_ARM_IDLE_PULSE_MS)
                                 ? POSHOLD_ARM_IDLE_PULSE_THRUST
                                 : POSHOLD_ARM_IDLE_THRUST;
        }
      }
      return;
    }

    case POSHOLD_PHASE_SPINUP: {
      if (climbNorm <= POSHOLD_SPINUP_ABORT_STICK) {
        enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_MANUAL_LAND, nowMs);
        return;
      }
      if (isAltHold) {
        if (input->altSensorCfg == ALT_CFG_TOF_ONLY ||
            input->altSensorCfg == ALT_CFG_BARO_TOF) {
          if (!input->tofAlive) {
            enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_TOF_DEAD, nowMs);
            return;
          }
          if (!input->tofEkfFresh) {
            enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_TOF_STALE, nowMs);
            return;
          }
        }
        if (!input->altEstReady) {
          enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_BARO_NOT_READY, nowMs);
          return;
        }
      } else {
        if (!input->tofAlive) {
          enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_TOF_DEAD, nowMs);
          return;
        }
        if (!input->tofEkfFresh) {
          enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_TOF_STALE, nowMs);
          return;
        }
      }
      if (fabsf(state->attitude.roll) > POSHOLD_MAX_SPINUP_TILT_DEG ||
          fabsf(state->attitude.pitch) > POSHOLD_MAX_SPINUP_TILT_DEG) {
        enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_TILT_EXCESSIVE, nowMs);
        return;
      }

      uint32_t elapsed = nowMs - ctx->phaseStartMs;
      if (elapsed >= POSHOLD_SPINUP_DURATION_MS) {
        ctx->groundZ = isfinite(state->position.z) ? fmaxf(0.0f, state->position.z) : 0.0f;
        ctx->takeoffTargetZ = clampf(ctx->groundZ + takeoffDeltaM,
                                     0.40f, maxHeightM);
        /* Continuous vertical reference starts smoothly at groundZ with velocity
         * feedforward (zero step jump and zero mid-climb modeVelocity->modeAbs switch). */
        ctx->targetZ = ctx->groundZ;
        ctx->holdX = 0.0f;
        ctx->holdY = 0.0f;
        ctx->xyLocked = false;
        ctx->xyMoving = false;
        ctx->xyBraking = false;
        ctx->takeoffUnweighted = false;
        ctx->xyLockStartMs = 0U;
        enterPhase(ctx, POSHOLD_PHASE_TAKEOFF, POSHOLD_REASON_NONE, nowMs);
        setpoint->mode.z = modeAbs;
        setpoint->position.z = ctx->targetZ;
        setpoint->velocity.z = 0.08f;
        setpoint->mode.x = modeDisable;
        setpoint->mode.y = modeDisable;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
        setpoint->attitude.roll = 0.0f;
        setpoint->attitude.pitch = 0.0f;
        setpoint->mode.yaw = modeVelocity;
        return;
      }

      float frac = (float)elapsed / (float)POSHOLD_SPINUP_DURATION_MS;
      setpoint->mode.z = modeDisable;
      setpoint->mode.x = modeDisable;
      setpoint->mode.y = modeDisable;
      setpoint->mode.roll = modeAbs;
      setpoint->mode.pitch = modeAbs;
      setpoint->mode.yaw = modeVelocity;
      setpoint->thrust = POSHOLD_SPINUP_THRUST_START +
                         frac * (POSHOLD_SPINUP_THRUST_END - POSHOLD_SPINUP_THRUST_START);
      return;
    }

    case POSHOLD_PHASE_TAKEOFF: {
      uint32_t elapsed = nowMs - ctx->phaseStartMs;
      const float curZ = isfinite(state->position.z) ? state->position.z : ctx->groundZ;
      const float curVz = isfinite(state->velocity.z) ? state->velocity.z : 0.0f;
      const float relZ = fmaxf(0.0f, curZ - ctx->groundZ);
      const bool hasTofInMode =
          input->inPosHoldMode ||
          input->altSensorCfg == ALT_CFG_TOF_ONLY ||
          input->altSensorCfg == ALT_CFG_BARO_TOF;

      if (climbNorm <= POSHOLD_TAKEOFF_ABORT_STICK) {
        if (relZ < POSHOLD_TAKEOFF_ABORT_CUTOFF_Z_M) {
          enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_MANUAL_LAND, nowMs);
          zeroSetpoint(setpoint);
          return;
        }
        ctx->targetZ = curZ;
        latchCurrentXYForLanding(ctx, state);
        enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_MANUAL_LAND, nowMs);
        setpoint->mode.z = modeVelocity;
        setpoint->velocity.z = -POSHOLD_LAND_SPEED_MS;
        if (!isAltHold && ctx->xyLocked && input->flowAlive) {
          setpoint->mode.x = modeAbs;
          setpoint->mode.y = modeAbs;
          setpoint->position.x = ctx->holdX;
          setpoint->position.y = ctx->holdY;
        } else {
          setpoint->mode.roll = modeAbs;
          setpoint->mode.pitch = modeAbs;
          setpoint->attitude.roll = isAltHold ? rollDegCmd : 0.0f;
          setpoint->attitude.pitch = isAltHold ? pitchDegCmd : 0.0f;
        }
        setpoint->mode.yaw = modeVelocity;
        setpoint->attitudeRate.yaw = 0.0f;
        return;
      }

      const bool tofClearOfFloor =
          input->tofAlive &&
          (input->tofRawMm >= POSHOLD_CLEAR_FLOOR_RAW_MM ||
           input->tofHeightM >= POSHOLD_CLEAR_FLOOR_Z_M);
      const bool clearOfFloor = hasTofInMode
          ? (tofClearOfFloor && (state->position.z >= ctx->groundZ + 0.018f))
          : (relZ >= 0.045f);
      const bool airborne = (state->position.z >= ctx->groundZ + POSHOLD_AIRBORNE_DELTA_Z_M);

      if (!isAltHold) {
        const bool tofOkNow = airborne ? (input->tofAlive && input->tofValidFresh)
                                       : (input->tofAlive && input->tofEkfFresh);
        if (!tofOkNow) {
          ctx->targetZ = state->position.z;
          latchCurrentXYForLanding(ctx, state);
          enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_TOF_STALE, nowMs);
          setpoint->mode.z = modeVelocity;
          setpoint->velocity.z = -POSHOLD_LAND_SPEED_MS;
          setpoint->mode.roll = modeAbs;
          setpoint->mode.pitch = modeAbs;
          setpoint->mode.yaw = modeVelocity;
          return;
        }
      } else {
        /* ALTHOLD sensor validity during climb. */
        if (input->altSensorCfg == ALT_CFG_TOF_ONLY) {
          if (!input->tofAlive) {
            ctx->targetZ = curZ;
            enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_TOF_DEAD, nowMs);
            setpoint->mode.z = modeVelocity;
            setpoint->velocity.z = -POSHOLD_LAND_SPEED_MS;
            setpoint->mode.roll = modeAbs;
            setpoint->mode.pitch = modeAbs;
            setpoint->mode.yaw = modeVelocity;
            return;
          }
          const bool tofOkClimb = airborne
              ? (input->tofValidFresh || input->altTofRangeExceeded)
              : input->tofEkfFresh;
          if (!tofOkClimb) {
            ctx->targetZ = curZ;
            enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_TOF_STALE, nowMs);
            setpoint->mode.z = modeVelocity;
            setpoint->velocity.z = -POSHOLD_LAND_SPEED_MS;
            setpoint->mode.roll = modeAbs;
            setpoint->mode.pitch = modeAbs;
            setpoint->mode.yaw = modeVelocity;
            return;
          }
        } else if (!input->altEstReady) {
          ctx->targetZ = curZ;
          enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_BARO_NOT_READY, nowMs);
          setpoint->mode.z = modeVelocity;
          setpoint->velocity.z = -ALTHOLD_BARO_LAND_SPEED_MS;
          setpoint->mode.roll = modeAbs;
          setpoint->mode.pitch = modeAbs;
          setpoint->mode.yaw = modeVelocity;
          return;
        }
      }

      if (!airborne && elapsed >= POSHOLD_TAKEOFF_TIMEOUT_MS) {
        enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_TAKEOFF_TIMEOUT, nowMs);
        return;
      }

      const bool stillPinnedOnFloor = hasTofInMode
          ? (relZ < 0.014f && input->tofRawMm < 20)
          : (relZ < 0.016f && fabsf(curVz) < 0.035f);
      if (elapsed >= ((POSHOLD_TAKEOFF_UNWEIGHT_MAX_MS * 9U) / 10U) &&
          input->highThrustNoLift && stillPinnedOnFloor) {
        if (ctx->highThrustNoLiftStartMs == 0U) {
          ctx->highThrustNoLiftStartMs = (nowMs != 0U) ? nowMs : 1U;
        } else if ((nowMs - ctx->highThrustNoLiftStartMs) >=
                   POSHOLD_NO_LIFT_FAULT_CONFIRM_MS) {
          enterPhase(ctx, POSHOLD_PHASE_ESTOP, POSHOLD_REASON_PROP_MOTOR_FAULT, nowMs);
          zeroSetpoint(setpoint);
          return;
        }
      } else {
        ctx->highThrustNoLiftStartMs = 0U;
      }

      if (!ctx->takeoffUnweighted) {
        const bool tofBreakaway =
            hasTofInMode && input->tofAlive && (input->tofRawMm >= 18) && (curVz >= 0.035f);
        const bool baroBreakaway =
            !hasTofInMode && (relZ >= 0.018f || (curVz >= 0.050f && elapsed >= 140U));
        if (relZ >= 0.012f || (curVz >= 0.045f && relZ >= 0.005f) ||
            tofBreakaway || baroBreakaway || elapsed >= POSHOLD_TAKEOFF_UNWEIGHT_MAX_MS) {
          ctx->takeoffUnweighted = true;
          ctx->targetZ = clampf(curZ, ctx->groundZ, ctx->takeoffTargetZ);
        }
      }
      float climbVel = 0.14f;
      if (!ctx->takeoffUnweighted) {
        ctx->targetZ = clampf(curZ, ctx->groundZ, ctx->takeoffTargetZ);
      } else {
        const float remGoal = ctx->takeoffTargetZ - ctx->targetZ;
        if (remGoal <= 0.002f) {
          climbVel = 0.0f;
          ctx->targetZ = ctx->takeoffTargetZ;
        } else {
          const float vBrake = sqrtf(2.0f * POSHOLD_TAKEOFF_FLARE_DECEL_MS2 * remGoal);
          const float vRamp = clampf(0.14f + fmaxf(0.0f, relZ - 0.016f) * 1.2f,
                                     0.14f, POSHOLD_TAKEOFF_SPEED_MS);
          climbVel = fminf(vRamp, vBrake);
          const float stepDt = (dt > 0.0f) ? dt : 0.010f;
          ctx->targetZ = clampf(ctx->targetZ + climbVel * stepDt,
                                ctx->groundZ, ctx->takeoffTargetZ);
          const float zLeash = (!hasTofInMode)
              ? (0.060f + 0.040f * clampf((relZ - 0.016f) / 0.080f, 0.0f, 1.0f))
              : (0.035f + 0.035f * clampf((relZ - 0.016f) / 0.050f, 0.0f, 1.0f));
          if (ctx->targetZ > curZ + zLeash) {
            ctx->targetZ = clampf(curZ + zLeash, ctx->groundZ, ctx->takeoffTargetZ);
          } else if (!isAltHold && curZ > ctx->targetZ + 0.018f &&
                     curZ < ctx->takeoffTargetZ - 0.035f) {
            ctx->targetZ = clampf(curZ - 0.010f, ctx->groundZ, ctx->takeoffTargetZ);
          }
          if (isAltHold && curZ > ctx->targetZ) {
            /* Never drag an already-climbed ALTHOLD aircraft back down to a lagging ramp. */
            ctx->targetZ = clampf(curZ, ctx->groundZ, ctx->takeoffTargetZ);
          }
        }
      }
      setpoint->mode.z = modeAbs;
      setpoint->position.z = ctx->targetZ;
      setpoint->velocity.z = climbVel;
      setpoint->mode.yaw = modeVelocity;
      setpoint->attitudeRate.yaw = 0.0f;

      if (!isAltHold && clearOfFloor && input->flowAlive) {
        if (!ctx->xyLocked) {
          ctx->holdX = 0.0f;
          ctx->holdY = 0.0f;
          ctx->xyLocked = true;
          ctx->xyLockStartMs = nowMs;
        }
        ctx->xyMoving = false;
        ctx->xyBraking = false;
        setpoint->mode.x = modeAbs;
        setpoint->mode.y = modeAbs;
        setpoint->position.x = ctx->holdX;
        setpoint->position.y = ctx->holdY;
      } else {
        setpoint->mode.x = modeDisable;
        setpoint->mode.y = modeDisable;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
        /* Full +-15 deg pilot right-stick authority immediately once unweighted off skids! */
        const bool allowPilotTilt = isAltHold && (ctx->takeoffUnweighted || clearOfFloor);
        setpoint->attitude.roll = allowPilotTilt ? rollDegCmd : 0.0f;
        setpoint->attitude.pitch = allowPilotTilt ? pitchDegCmd : 0.0f;
      }

      const float doneErr = (!hasTofInMode)
          ? ALTHOLD_BARO_TAKEOFF_DONE_ERR_M
          : POSHOLD_TAKEOFF_DONE_ERR_M;
      const bool reachedHeight = isAltHold
          ? (curZ >= ctx->takeoffTargetZ - doneErr)
          : ((ctx->targetZ >= ctx->takeoffTargetZ - 0.008f) &&
             (fabsf(curZ - ctx->takeoffTargetZ) <= doneErr));
      if (airborne && (reachedHeight || elapsed >= POSHOLD_TAKEOFF_SETTLE_MS)) {
        ctx->targetZ = ctx->takeoffTargetZ;
        if (!isAltHold && !ctx->xyLocked) {
          ctx->holdX = state->position.x;
          ctx->holdY = state->position.y;
          ctx->xyLocked = true;
          ctx->xyLockStartMs = nowMs;
        }
        ctx->xyMoving = false;
        ctx->xyBraking = false;
        enterPhase(ctx, POSHOLD_PHASE_HOVER, POSHOLD_REASON_NONE, nowMs);
      }
      return;
    }

    case POSHOLD_PHASE_HOVER: {
      if (!isAltHold) {
        if (!input->tofAlive || !input->tofValidFresh) {
          ctx->targetZ = state->position.z;
          latchCurrentXYForLanding(ctx, state);
          enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_TOF_STALE, nowMs);
          setpoint->mode.z = modeVelocity;
          setpoint->velocity.z = -POSHOLD_LAND_SPEED_MS;
          setpoint->mode.roll = modeAbs;
          setpoint->mode.pitch = modeAbs;
          setpoint->mode.yaw = modeVelocity;
          return;
        }
      } else {
        /* ALTHOLD_MODE sensor envelope handling across Baro-only, ToF-only, and Baro+ToF:
         * - Baro+ToF: climbs seamlessly past ToF ceiling on fused Baro+IMU (never aborts on ToF range loss).
         * - ToF-only: if ToF hardware I2C dies -> emergency landing; if ToF exceeds max height ceiling ->
         *   controlled IMU-Vz recovery descent (-0.12 m/s) back into ToF lock (or full landing if >3.2s).
         * - Baro-only: if estimator becomes invalid -> controlled landing. */
        if (input->altSensorCfg == ALT_CFG_TOF_ONLY) {
          if (!input->tofAlive) {
            ctx->targetZ = state->position.z;
            enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_TOF_DEAD, nowMs);
            setpoint->mode.z = modeVelocity;
            setpoint->velocity.z = -POSHOLD_LAND_SPEED_MS;
            setpoint->mode.roll = modeAbs;
            setpoint->mode.pitch = modeAbs;
            setpoint->attitude.roll = rollDegCmd;
            setpoint->attitude.pitch = pitchDegCmd;
            setpoint->mode.yaw = modeVelocity;
            setpoint->attitudeRate.yaw = -yawRateDegS;
            return;
          }
          if (input->altTofRangeExceeded || !input->tofValidFresh) {
            if (ctx->tofOorStartMs == 0U) {
              ctx->tofOorStartMs = (nowMs != 0U) ? nowMs : 1U;
            }
            ctx->reason = POSHOLD_REASON_TOF_OUT_OF_RANGE;
            if ((nowMs - ctx->tofOorStartMs) >= ALTHOLD_TOF_OOR_LAND_MS) {
              ctx->targetZ = state->position.z;
              enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_TOF_OUT_OF_RANGE, nowMs);
              setpoint->mode.z = modeVelocity;
              setpoint->velocity.z = -POSHOLD_LAND_SPEED_MS;
              setpoint->mode.roll = modeAbs;
              setpoint->mode.pitch = modeAbs;
              setpoint->attitude.roll = rollDegCmd;
              setpoint->attitude.pitch = pitchDegCmd;
              setpoint->mode.yaw = modeVelocity;
              setpoint->attitudeRate.yaw = 0.0f;
              return;
            }
            const float userPullVz = (climbNorm < -POSHOLD_Z_DEADZONE)
                ? (-0.12f + climbNorm * 0.08f)
                : -0.12f;
            ctx->targetZ = clampf(state->position.z, 0.35f, 1.65f);
            setpoint->mode.z = modeVelocity;
            setpoint->velocity.z = userPullVz;
            setpoint->mode.x = modeDisable;
            setpoint->mode.y = modeDisable;
            setpoint->mode.roll = modeAbs;
            setpoint->mode.pitch = modeAbs;
            setpoint->attitude.roll = rollDegCmd;
            setpoint->attitude.pitch = pitchDegCmd;
            setpoint->mode.yaw = modeVelocity;
            setpoint->attitudeRate.yaw = -yawRateDegS;
            return;
          }
          if (ctx->tofOorStartMs != 0U) {
            ctx->tofOorStartMs = 0U;
            ctx->targetZ = clampf(state->position.z, 0.18f, 1.65f);
            if (ctx->reason == POSHOLD_REASON_TOF_OUT_OF_RANGE) {
              ctx->reason = POSHOLD_REASON_NONE;
            }
          }
        } else if (!input->altEstReady) {
          ctx->targetZ = state->position.z;
          enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_BARO_NOT_READY, nowMs);
          setpoint->mode.z = modeVelocity;
          setpoint->velocity.z = -ALTHOLD_BARO_LAND_SPEED_MS;
          setpoint->mode.roll = modeAbs;
          setpoint->mode.pitch = modeAbs;
          setpoint->attitude.roll = rollDegCmd;
          setpoint->attitude.pitch = pitchDegCmd;
          setpoint->mode.yaw = modeVelocity;
          setpoint->attitudeRate.yaw = 0.0f;
          return;
        }
      }

      const bool baroOnlyMode = (isAltHold && input->altSensorCfg == ALT_CFG_BARO_ONLY);
      const float maxClimbRate = baroOnlyMode ? ALTHOLD_BARO_CLIMB_RATE_MAX_MS : POSHOLD_CLIMB_RATE_MAX_MS;
      const float maxDescRate = baroOnlyMode ? ALTHOLD_BARO_DESCENT_RATE_MAX_MS : POSHOLD_DESCENT_RATE_MAX_MS;
      const float slowdownStartM = (!isAltHold) ? (POSHOLD_MAX_HEIGHT_M - 0.15f) :
          ((input->altSensorCfg == ALT_CFG_TOF_ONLY) ? ALTHOLD_TOF_ONLY_SLOWDOWN_M : ALTHOLD_BARO_SLOWDOWN_M);

      float hoverVzFf = 0.0f;
      if (climbNorm > POSHOLD_Z_DEADZONE) {
        float scale = (climbNorm - POSHOLD_Z_DEADZONE) / (1.0f - POSHOLD_Z_DEADZONE);
        float ceilingScale = 1.0f;
        const float curH = fmaxf(state->position.z, ctx->targetZ);
        if (curH > slowdownStartM && maxHeightM > slowdownStartM) {
          ceilingScale = clampf((maxHeightM - curH) / (maxHeightM - slowdownStartM), 0.0f, 1.0f);
        }
        hoverVzFf = scale * maxClimbRate * ceilingScale;
        ctx->targetZ += hoverVzFf * dt;
        ctx->nearGroundDescendStartMs = 0U;
      } else if (climbNorm < -POSHOLD_Z_DEADZONE) {
        float scale = (-climbNorm - POSHOLD_Z_DEADZONE) / (1.0f - POSHOLD_Z_DEADZONE);
        hoverVzFf = -scale * maxDescRate;
        ctx->targetZ += hoverVzFf * dt;

        const float landTrigZ = baroOnlyMode ? ALTHOLD_BARO_NEAR_GROUND_Z_M : POSHOLD_NEAR_GROUND_Z_M;
        const uint32_t landConfirmMs = baroOnlyMode ? ALTHOLD_BARO_LAND_STICK_MS : POSHOLD_LAND_STICK_CONFIRM_MS;
        const bool explicitBaroFullDown =
            baroOnlyMode && (climbNorm <= -0.75f) && (state->position.z <= 0.60f);
        if (climbNorm <= POSHOLD_LAND_STICK_THRESHOLD &&
            (state->position.z <= landTrigZ || explicitBaroFullDown)) {
          if (ctx->nearGroundDescendStartMs == 0U) {
            ctx->nearGroundDescendStartMs = nowMs;
          } else if ((nowMs - ctx->nearGroundDescendStartMs) >=
                     (explicitBaroFullDown ? 550U : landConfirmMs)) {
            latchCurrentXYForLanding(ctx, state);
            enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_MANUAL_LAND, nowMs);
            setpoint->mode.z = modeVelocity;
            setpoint->velocity.z = baroOnlyMode ? -ALTHOLD_BARO_FLARE_SPEED_MS : -POSHOLD_LAND_FLARE_MIN_SPEED_MS;
            setpoint->mode.roll = modeAbs;
            setpoint->mode.pitch = modeAbs;
            setpoint->attitude.roll = isAltHold ? rollDegCmd : 0.0f;
            setpoint->attitude.pitch = isAltHold ? pitchDegCmd : 0.0f;
            setpoint->mode.yaw = modeVelocity;
            return;
          }
        } else {
          ctx->nearGroundDescendStartMs = 0U;
        }
      } else {
        ctx->nearGroundDescendStartMs = 0U;
      }

      const float minHoverTargetZ = baroOnlyMode ? 0.22f : 0.08f;
      ctx->targetZ = clampf(ctx->targetZ, minHoverTargetZ, maxHeightM);
      setpoint->mode.z = modeAbs;
      setpoint->position.z = ctx->targetZ;
      setpoint->velocity.z = hoverVzFf;

      if (isAltHold) {
        setpoint->mode.x = modeDisable;
        setpoint->mode.y = modeDisable;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
        setpoint->attitude.roll = rollDegCmd;
        setpoint->attitude.pitch = pitchDegCmd;
        setpoint->mode.yaw = modeVelocity;
        setpoint->attitudeRate.yaw = -yawRateDegS;
        return;
      }

      if (!input->flowAlive) {
        ctx->xyLocked = false;
        ctx->xyMoving = false;
        ctx->xyBraking = false;
        ctx->cmdVxBody = 0.0f;
        ctx->cmdVyBody = 0.0f;
        ctx->reason = POSHOLD_REASON_FLOW_STALE;
        setpoint->mode.x = modeDisable;
        setpoint->mode.y = modeDisable;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
        setpoint->attitude.roll = 0.0f;
        setpoint->attitude.pitch = 0.0f;
      } else {
        const float stepDt = (dt > 0.0f) ? dt : 0.010f;
        ctx->hoverEntryStickRamp = clampf(
            ctx->hoverEntryStickRamp + stepDt / POSHOLD_HOVER_STICK_RAMP_S, 0.0f, 1.0f);
        const bool stickActive = (fabsf(bodyVxNorm) > POSHOLD_XY_DEADZONE ||
                                  fabsf(bodyVyNorm) > POSHOLD_XY_DEADZONE);
        float desVxBody = 0.0f;
        float desVyBody = 0.0f;
        if (fabsf(bodyVxNorm) > POSHOLD_XY_DEADZONE) {
          const float sx = (bodyVxNorm >= 0.0f) ? 1.0f : -1.0f;
          const float ux = clampf((fabsf(bodyVxNorm) - POSHOLD_XY_DEADZONE) /
                                      (1.0f - POSHOLD_XY_DEADZONE),
                                  0.0f, 1.0f);
          const float expoX = 0.45f * ux + 0.55f * ux * ux;
          desVxBody = sx * expoX * POSHOLD_XY_VEL_MAX_MS * ctx->hoverEntryStickRamp;
        }
        if (fabsf(bodyVyNorm) > POSHOLD_XY_DEADZONE) {
          const float sy = (bodyVyNorm >= 0.0f) ? 1.0f : -1.0f;
          const float uy = clampf((fabsf(bodyVyNorm) - POSHOLD_XY_DEADZONE) /
                                      (1.0f - POSHOLD_XY_DEADZONE),
                                  0.0f, 1.0f);
          const float expoY = 0.45f * uy + 0.55f * uy * uy;
          desVyBody = sy * expoY * POSHOLD_XY_VEL_MAX_MS * ctx->hoverEntryStickRamp;
        }

        const float maxDv =
            (stickActive ? POSHOLD_XY_ACCEL_MAX_MS2 : POSHOLD_XY_BRAKE_ACCEL_MS2) * stepDt;
        const float errVx = desVxBody - ctx->cmdVxBody;
        const float errVy = desVyBody - ctx->cmdVyBody;
        ctx->cmdVxBody += clampf(errVx, -maxDv, maxDv);
        ctx->cmdVyBody += clampf(errVy, -maxDv, maxDv);
        if (!stickActive && fabsf(ctx->cmdVxBody) < 0.004f) ctx->cmdVxBody = 0.0f;
        if (!stickActive && fabsf(ctx->cmdVyBody) < 0.004f) ctx->cmdVyBody = 0.0f;

        if (!ctx->xyLocked && !ctx->xyMoving) {
          ctx->holdX = state->position.x;
          ctx->holdY = state->position.y;
          ctx->xyLocked = true;
          ctx->xyLockStartMs = nowMs;
        }

        if (stickActive) {
          ctx->xyLocked = false;
          ctx->xyMoving = true;
          ctx->xyBraking = false;
          ctx->xyBrakeStartMs = 0U;
          ctx->xyBrakeCalmStartMs = 0U;
          ctx->xyLockStartMs = 0U;
          const float yawRad = state->attitude.yaw * 0.01745329252f;
          const float cy = cosf(yawRad);
          const float sy = sinf(yawRad);
          const float vxWorld = ctx->cmdVxBody * cy - ctx->cmdVyBody * sy;
          const float vyWorld = ctx->cmdVxBody * sy + ctx->cmdVyBody * cy;
          ctx->holdX += vxWorld * stepDt;
          ctx->holdY += vyWorld * stepDt;
          if (isfinite(state->position.x) && isfinite(state->position.y)) {
            ctx->holdX = clampf(ctx->holdX,
                                state->position.x - POSHOLD_XY_REF_LEASH_M,
                                state->position.x + POSHOLD_XY_REF_LEASH_M);
            ctx->holdY = clampf(ctx->holdY,
                                state->position.y - POSHOLD_XY_REF_LEASH_M,
                                state->position.y + POSHOLD_XY_REF_LEASH_M);
          }
        } else if (ctx->xyMoving) {
          ctx->xyLocked = false;
          ctx->xyBraking = true;
          ctx->xyLockStartMs = 0U;
          if (ctx->xyBrakeStartMs == 0U) {
            ctx->xyBrakeStartMs = nowMs;
            ctx->xyBrakeCalmStartMs = 0U;
          }
          if (isfinite(state->position.x) && isfinite(state->position.y)) {
            ctx->holdX = state->position.x;
            ctx->holdY = state->position.y;
          }
          const bool refCmdZero =
              (fabsf(ctx->cmdVxBody) == 0.0f) && (fabsf(ctx->cmdVyBody) == 0.0f);
          const float speedXY =
              (isfinite(state->velocity.x) && isfinite(state->velocity.y))
                  ? hypotf(state->velocity.x, state->velocity.y)
                  : 0.0f;
          const bool calmNow =
              refCmdZero &&
              (speedXY <= 0.045f) &&
              (fabsf(state->attitude.roll) <= POSHOLD_XY_BRAKE_TILT_DEG) &&
              (fabsf(state->attitude.pitch) <= POSHOLD_XY_BRAKE_TILT_DEG);
          if (calmNow) {
            if (ctx->xyBrakeCalmStartMs == 0U) {
              ctx->xyBrakeCalmStartMs = nowMs;
            }
          } else {
            ctx->xyBrakeCalmStartMs = 0U;
          }
          const uint32_t brakeElapsedMs = nowMs - ctx->xyBrakeStartMs;
          const bool calmConfirmed =
              (ctx->xyBrakeCalmStartMs != 0U) &&
              ((nowMs - ctx->xyBrakeCalmStartMs) >= 80U);
          if (refCmdZero && (calmConfirmed || brakeElapsedMs >= 950U)) {
            ctx->xyMoving = false;
            ctx->xyBraking = false;
            ctx->xyBrakeStartMs = 0U;
            ctx->xyBrakeCalmStartMs = 0U;
            ctx->xyLocked = true;
            ctx->xyLockStartMs = nowMs;
          }
        }

        setpoint->mode.x = modeAbs;
        setpoint->mode.y = modeAbs;
        setpoint->position.x = ctx->holdX;
        setpoint->position.y = ctx->holdY;
        setpoint->velocity_body = true;
        setpoint->velocity.x = ctx->cmdVxBody;
        setpoint->velocity.y = ctx->cmdVyBody;
      }

      setpoint->mode.yaw = modeVelocity;
      setpoint->attitudeRate.yaw = -yawRateDegS;
      return;
    }

    case POSHOLD_PHASE_LANDING: {
      if (!isfinite(state->attitude.roll) || !isfinite(state->attitude.pitch) ||
          fabsf(state->attitude.roll) > POSHOLD_MAX_LANDING_TILT_DEG ||
          fabsf(state->attitude.pitch) > POSHOLD_MAX_LANDING_TILT_DEG) {
        enterPhase(ctx, POSHOLD_PHASE_ESTOP, POSHOLD_REASON_TUMBLED, nowMs);
        zeroSetpoint(setpoint);
        return;
      }
      uint32_t elapsed = nowMs - ctx->phaseStartMs;
      ctx->landingProtection = true;

      const bool tofUsable = isAltHold
          ? ((input->altSensorCfg == ALT_CFG_TOF_ONLY || input->altSensorCfg == ALT_CFG_BARO_TOF) &&
             input->tofAlive && input->altTofActive && input->tofEkfFresh)
          : (input->tofAlive && input->tofEkfFresh);

      float landingControlZ = isfinite(state->position.z) ? fmaxf(0.0f, state->position.z) : 0.0f;
      if (tofUsable) {
        const float estZ = isfinite(state->position.z) ? state->position.z : input->tofHeightM;
        const float controlZ = isfinite(input->tofHeightM)
                                   ? fminf(fmaxf(0.0f, estZ), fmaxf(0.0f, input->tofHeightM))
                                   : fmaxf(0.0f, estZ);
        landingControlZ = controlZ;
        ctx->targetZ = controlZ;

        float descentSpeed = POSHOLD_LAND_SPEED_MS;
        if (controlZ <= POSHOLD_LAND_FLARE_END_Z_M) {
          descentSpeed = POSHOLD_LAND_GROUND_BIAS_VZ_MS;
        } else if (controlZ < POSHOLD_LAND_FLARE_START_Z_M) {
          const float flareFrac = clampf(
              (controlZ - POSHOLD_LAND_FLARE_END_Z_M) /
                  (POSHOLD_LAND_FLARE_START_Z_M - POSHOLD_LAND_FLARE_END_Z_M),
              0.0f, 1.0f);
          descentSpeed = POSHOLD_LAND_FLARE_MIN_SPEED_MS +
                         flareFrac * (POSHOLD_LAND_SPEED_MS - POSHOLD_LAND_FLARE_MIN_SPEED_MS);
        }
        if (elapsed < 600U && controlZ > POSHOLD_LAND_FLARE_END_Z_M) {
          const float entryRamp = (float)elapsed / 600.0f;
          descentSpeed *= (0.15f + 0.85f * entryRamp);
        }
        setpoint->mode.z = modeVelocity;
        setpoint->velocity.z = -descentSpeed;
      } else if (isAltHold) {
        /* Baro-only landing, or Baro+ToF / ToF-only descending from above ToF lock:
         * smoothly ramp descent speed via fused IMU+Baro Vz without relying on baro z==0. */
        ctx->targetZ = landingControlZ;
        float descentSpeed = ALTHOLD_BARO_LAND_SPEED_MS;
        if (input->altSensorCfg == ALT_CFG_BARO_TOF && landingControlZ > 1.40f) {
          descentSpeed = ALTHOLD_HIGH_LAND_SPEED_MS;
        } else if (landingControlZ <= 0.48f || elapsed >= 2000U) {
          const float flareBlend = (landingControlZ <= 0.22f || elapsed >= 3000U)
              ? 0.0f
              : clampf((landingControlZ - 0.22f) / 0.26f, 0.0f, 1.0f);
          descentSpeed = ALTHOLD_BARO_FLARE_SPEED_MS +
                         flareBlend * (ALTHOLD_BARO_LAND_SPEED_MS - ALTHOLD_BARO_FLARE_SPEED_MS);
        }
        if (elapsed < 600U) {
          const float entryRamp = (float)elapsed / 600.0f;
          descentSpeed *= (0.18f + 0.82f * entryRamp);
        }
        setpoint->mode.z = modeVelocity;
        setpoint->velocity.z = -descentSpeed;
      } else {
        ctx->touchdownSpoolActive = false;
        setpoint->mode.z = modeVelocity;
        setpoint->velocity.z = -POSHOLD_LAND_SPEED_MS;
      }

      if (isAltHold) {
        setpoint->mode.x = modeDisable;
        setpoint->mode.y = modeDisable;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
        setpoint->attitude.roll = rollDegCmd;
        setpoint->attitude.pitch = pitchDegCmd;
      } else {
        if (ctx->touchdownSpoolActive || landingControlZ <= POSHOLD_LAND_XY_ABS_MIN_Z_M) {
          ctx->landingVelModeLatch = true;
        }
        const bool flowQualityOk = (input->flowSqual == 0U || input->flowSqual >= 22U);
        if (input->flowAlive && tofUsable && !ctx->touchdownSpoolActive &&
            !ctx->landingVelModeLatch &&
            landingControlZ > POSHOLD_LAND_XY_ABS_MIN_Z_M && ctx->xyLocked) {
          setpoint->mode.x = modeAbs;
          setpoint->mode.y = modeAbs;
          setpoint->position.x = ctx->holdX;
          setpoint->position.y = ctx->holdY;
        } else if (input->flowAlive && tofUsable &&
                   (flowQualityOk || ctx->touchdownSpoolActive ||
                    landingControlZ <= POSHOLD_LAND_XY_VEL_MIN_Z_M ||
                    input->tofRawMm <= POSHOLD_LAND_XY_VEL_MIN_RAW_MM)) {
          setpoint->mode.x = modeVelocity;
          setpoint->mode.y = modeVelocity;
          setpoint->velocity_body = true;
          setpoint->velocity.x = 0.0f;
          setpoint->velocity.y = 0.0f;
        } else {
          setpoint->mode.x = modeDisable;
          setpoint->mode.y = modeDisable;
          setpoint->mode.roll = modeAbs;
          setpoint->mode.pitch = modeAbs;
          setpoint->attitude.roll = 0.0f;
          setpoint->attitude.pitch = 0.0f;
        }
      }

      setpoint->mode.yaw = modeVelocity;
      setpoint->attitudeRate.yaw = 0.0f;

      bool touchdownNow = false;
      uint32_t requiredConfirmMs = POSHOLD_TOUCHDOWN_CONFIRM_MS;
      if (tofUsable) {
        const bool directFloorContact =
            (state->position.z <= POSHOLD_SPOOL_DOWN_Z_M) &&
            (input->tofHeightM <= POSHOLD_SPOOL_DOWN_TOF_M ||
             input->tofRawMm <= POSHOLD_SPOOL_DOWN_RAW_MM) &&
            (state->velocity.z >= POSHOLD_TOUCHDOWN_VZ_MIN_MS &&
             state->velocity.z <= POSHOLD_TOUCHDOWN_VZ_MAX_MS);
        const bool tofSolidFloor =
            !directFloorContact &&
            (elapsed >= 600U) &&
            (state->position.z <= 0.035f) &&
            (input->tofRawMm >= 0 && input->tofRawMm <= 34) &&
            (input->tofHeightM <= 0.034f);
        const bool thrustDeficitFloor =
            !directFloorContact && !tofSolidFloor &&
            (elapsed >= 500U) &&
            input->thrustDeficitTouchdown &&
            (state->position.z <= 0.060f) &&
            (input->tofHeightM <= 0.060f) &&
            (fabsf(state->velocity.z) <= 0.055f);
        const bool blockedLowSurface =
            !directFloorContact && !tofSolidFloor && !thrustDeficitFloor &&
            (state->position.z <= 0.055f) &&
            (input->tofHeightM <= 0.055f) &&
            (fabsf(state->velocity.z) <= 0.03f);
        touchdownNow = directFloorContact || tofSolidFloor || thrustDeficitFloor || blockedLowSurface;
        if (blockedLowSurface) {
          requiredConfirmMs = 800U;
        } else if (tofSolidFloor) {
          requiredConfirmMs = 150U;
        }
      } else if (isAltHold) {
        /* Physics multi-cue touchdown detector for Baro-only (and ToF-lost fallback):
         * Floor normal force arrests downward Vz (|vz|<=6.8 cm/s, quiet gyro/acc) while
         * closed-loop Vz controller sheds collective below 77% (or 64% deep) of hover thrust.
         * Works on any floor height (even raised tables) immune to +-30cm baro ground offset. */
        const float absVz = isfinite(state->velocity.z) ? fabsf(state->velocity.z) : 1.0f;
        const bool tofShowsAirborne =
            (input->altSensorCfg == ALT_CFG_TOF_ONLY || input->altSensorCfg == ALT_CFG_BARO_TOF) &&
            input->tofAlive && input->tofValidFresh &&
            isfinite(input->tofHeightM) && (input->tofHeightM > 0.12f);
        const bool notHighPreTof =
            !tofShowsAirborne &&
            !(input->altSensorCfg == ALT_CFG_TOF_ONLY && elapsed < 3500U) &&
            !(input->altSensorCfg == ALT_CFG_BARO_TOF && input->tofAlive &&
              landingControlZ > 0.75f && elapsed < 2500U);
        const bool baroPrimaryContact =
            notHighPreTof &&
            (elapsed >= 650U) &&
            input->thrustDeficitTouchdown &&
            input->attitudeStationary &&
            (absVz <= 0.072f);
        const bool baroLowSkidContact =
            notHighPreTof &&
            (elapsed >= 900U) &&
            (landingControlZ <= 0.12f) &&
            input->thrustDeficitTouchdown &&
            (absVz <= 0.085f);
        const bool baroDeepContact =
            !tofShowsAirborne &&
            (elapsed >= 750U) &&
            input->deepThrustDeficit &&
            (absVz <= 0.065f);
        touchdownNow = baroPrimaryContact || baroLowSkidContact || baroDeepContact;
        requiredConfirmMs = (baroDeepContact || baroLowSkidContact) ? 110U : ALTHOLD_BARO_TOUCHDOWN_CONFIRM_MS;
      } else {
        touchdownNow = (elapsed >= POSHOLD_TOF_STALE_LAND_MS);
      }

      if (touchdownNow) {
        if (ctx->touchdownStartMs == 0U) {
          ctx->touchdownStartMs = nowMs;
        }
        const uint32_t contactMs = nowMs - ctx->touchdownStartMs;
        const uint32_t spoolDelayMs =
            (requiredConfirmMs >= 800U) ? 650U :
            ((!tofUsable && isAltHold) ? 15U :
             ((requiredConfirmMs > POSHOLD_TOUCHDOWN_CONFIRM_MS) ? 15U : 10U));
        if ((tofUsable || isAltHold) && contactMs >= spoolDelayMs) {
          ctx->touchdownSpoolActive = true;
        }
      } else {
        ctx->touchdownStartMs = 0U;
        if ((!tofUsable && !isAltHold) || (tofUsable && state->position.z > 0.06f) ||
            (!tofUsable && isAltHold && !input->thrustDeficitTouchdown)) {
          ctx->touchdownSpoolActive = false;
        }
      }

      const bool touchdownConfirmed =
          (ctx->touchdownStartMs != 0U &&
           (nowMs - ctx->touchdownStartMs) >= requiredConfirmMs);
      const uint32_t maxLandTimeoutMs = isAltHold
          ? ALTHOLD_LAND_SAFETY_TIMEOUT_MS
          : POSHOLD_LAND_SAFETY_TIMEOUT_MS;
      const bool safetyTimeout = (elapsed >= maxLandTimeoutMs);

      if (touchdownConfirmed || safetyTimeout) {
        poshold_reason_t doneReason =
            (ctx->reason == POSHOLD_REASON_TOF_STALE ||
             ctx->reason == POSHOLD_REASON_TOF_DEAD ||
             ctx->reason == POSHOLD_REASON_LOW_BATTERY ||
             ctx->reason == POSHOLD_REASON_LINK_LOST)
                ? ctx->reason
                : POSHOLD_REASON_LANDED;
        enterPhase(ctx, POSHOLD_PHASE_GROUND, doneReason, nowMs);
        zeroSetpoint(setpoint);
      }
      return;
    }

    case POSHOLD_PHASE_ESTOP:
    default:
      zeroSetpoint(setpoint);
      return;
  }
}

const char *posholdPhaseName(poshold_phase_t phase)
{
  switch (phase) {
    case POSHOLD_PHASE_GROUND:  return "GROUND";
    case POSHOLD_PHASE_SPINUP:  return "SPINUP";
    case POSHOLD_PHASE_TAKEOFF: return "TAKEOFF";
    case POSHOLD_PHASE_HOVER:   return "HOVER";
    case POSHOLD_PHASE_LANDING: return "LANDING";
    case POSHOLD_PHASE_ESTOP:   return "ESTOP";
    default:                    return "UNKNOWN";
  }
}

const char *posholdReasonName(poshold_reason_t reason)
{
  switch (reason) {
    case POSHOLD_REASON_NONE:              return "NONE";
    case POSHOLD_REASON_WRONG_MODE:        return "WRONG_MODE";
    case POSHOLD_REASON_ESTOP:             return "ESTOP";
    case POSHOLD_REASON_TUMBLED:           return "TUMBLED";
    case POSHOLD_REASON_MOTORS_LOCKED:     return "MOTORS_LOCKED";
    case POSHOLD_REASON_LOW_BATTERY:       return "LOW_BATTERY";
    case POSHOLD_REASON_TILT_EXCESSIVE:    return "TILT_EXCESSIVE";
    case POSHOLD_REASON_TOF_STALE:         return "TOF_STALE";
    case POSHOLD_REASON_FLOW_STALE:        return "FLOW_STALE";
    case POSHOLD_REASON_TAKEOFF_TIMEOUT:   return "TAKEOFF_TIMEOUT";
    case POSHOLD_REASON_MANUAL_LAND:       return "MANUAL_LAND";
    case POSHOLD_REASON_LINK_LOST:         return "LINK_LOST";
    case POSHOLD_REASON_LANDED:            return "LANDED";
    case POSHOLD_REASON_TOF_DEAD:          return "TOF_DEAD";
    case POSHOLD_REASON_TOF_TOO_HIGH:      return "TOF_TOO_HIGH";
    case POSHOLD_REASON_PROP_MOTOR_FAULT:  return "PROP_MOTOR_FAULT";
    case POSHOLD_REASON_BARO_NOT_READY:     return "BARO_NOT_READY";
    case POSHOLD_REASON_TOF_OUT_OF_RANGE:   return "TOF_OUT_OF_RANGE";
    case POSHOLD_REASON_IMU_NOT_CALIBRATED: return "IMU_NOT_CALIBRATED";
    default:                                return "UNKNOWN";
  }
}
