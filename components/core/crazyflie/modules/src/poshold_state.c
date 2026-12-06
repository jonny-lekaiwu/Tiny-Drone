#include <math.h>
#include <string.h>

#include "poshold_state.h"

/* Tuned constants for Tiny-Drone POSHOLD (PX4 takeoff/land state design + 1:1 Crazyflie hover). */
#define POSHOLD_TAKEOFF_HEIGHT_M          0.50f
#define POSHOLD_MAX_HEIGHT_M              1.50f
#define POSHOLD_GROUND_TOF_MIN_M          0.00f
#define POSHOLD_GROUND_TOF_MAX_M          0.45f
#define POSHOLD_AIRBORNE_DELTA_Z_M        0.08f
#define POSHOLD_NEAR_GROUND_Z_M           0.18f
#define POSHOLD_TOUCHDOWN_Z_M             0.10f
#define POSHOLD_TOUCHDOWN_VZ_MAX_MS       0.12f
#define POSHOLD_MAX_GROUND_TILT_DEG       12.0f
#define POSHOLD_MAX_SPINUP_TILT_DEG       15.0f

#define POSHOLD_SPINUP_DURATION_MS        300U
#define POSHOLD_SPINUP_THRUST_START       6000.0f
#define POSHOLD_SPINUP_THRUST_END         18000.0f

#define POSHOLD_TAKEOFF_SPEED_MS          0.30f
#define POSHOLD_TAKEOFF_TIMEOUT_MS        3500U
#define POSHOLD_TAKEOFF_SETTLE_MS         2500U
#define POSHOLD_TAKEOFF_DONE_ERR_M        0.08f

#define POSHOLD_CLIMB_RATE_MAX_MS         0.35f
#define POSHOLD_DESCENT_RATE_MAX_MS       0.25f
#define POSHOLD_LAND_SPEED_MS             0.25f
#define POSHOLD_XY_VEL_MAX_MS             0.60f

#define POSHOLD_Z_DEADZONE                0.10f
#define POSHOLD_XY_DEADZONE               0.08f
#define POSHOLD_LAND_STICK_THRESHOLD      (-0.25f)
#define POSHOLD_LAND_STICK_CONFIRM_MS     300U
#define POSHOLD_TOUCHDOWN_CONFIRM_MS      400U
#define POSHOLD_TOF_STALE_LAND_MS         3000U
#define POSHOLD_LAND_SAFETY_TIMEOUT_MS    8000U
#define POSHOLD_XY_BRAKE_MAX_MS           300U
#define POSHOLD_XY_BRAKE_SPEED_MS         0.15f

#define POSHOLD_LINK_STABILIZE_MS         500U
#define POSHOLD_LINK_SHUTDOWN_MS          1000U
#define POSHOLD_SPINUP_LINK_GRACE_MS      250U
#define POSHOLD_TAKEOFF_RETRY_WINDOW_MS   600U

static float clampf(float v, float lo, float hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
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
  ctx->xyBrakeStartMs = 0U;
  ctx->pendingTakeoffUntilMs = 0U;
  ctx->spinupActive = (phase == POSHOLD_PHASE_SPINUP);
  ctx->landingProtection = (phase == POSHOLD_PHASE_LANDING);

  if (phase == POSHOLD_PHASE_GROUND || phase == POSHOLD_PHASE_ESTOP) {
    ctx->xyLocked = false;
    ctx->xyMoving = false;
    ctx->xyBraking = false;
  }
}

static poshold_reason_t checkPreTakeoffInterlocks(const state_t *state,
                                                  const poshold_input_t *input)
{
  if (!input->inPosHoldMode) {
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
    enterPhase(ctx, POSHOLD_PHASE_ESTOP, r, nowMs);
    return;
  }

  if (!input->inPosHoldMode) {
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
    enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_LOW_BATTERY, nowMs);
  }

  if (cmd == POSHOLD_CMD_LAND) {
    ctx->pendingTakeoffUntilMs = 0U;
    if (ctx->phase == POSHOLD_PHASE_SPINUP) {
      enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_MANUAL_LAND, nowMs);
      return;
    }
    if (ctx->phase == POSHOLD_PHASE_TAKEOFF || ctx->phase == POSHOLD_PHASE_HOVER) {
      ctx->targetZ = state->position.z;
      enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_MANUAL_LAND, nowMs);
    }
  }

  float climbNorm = linkStabilize ? 0.0f : clampf(input->climbNorm, -1.0f, 1.0f);
  float bodyVxNorm = linkStabilize ? 0.0f : clampf(input->bodyVxNorm, -1.0f, 1.0f);
  float bodyVyNorm = linkStabilize ? 0.0f : clampf(input->bodyVyNorm, -1.0f, 1.0f);
  float yawRateDegS = linkStabilize ? 0.0f : input->yawRateDegS;

  switch (ctx->phase) {
    case POSHOLD_PHASE_GROUND: {
      ctx->spinupActive = false;
      ctx->landingProtection = false;
      if (cmd == POSHOLD_CMD_TAKEOFF) {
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
          ctx->reason = block;
          ctx->pendingTakeoffUntilMs = 0U;
          return;
        }
        const bool linkReady = (input->linkAgeMs <= POSHOLD_LINK_STABILIZE_MS);
        if (block != POSHOLD_REASON_NONE || !linkReady) {
          if (nowMs >= ctx->pendingTakeoffUntilMs) {
            ctx->reason = (block != POSHOLD_REASON_NONE)
                              ? block
                              : POSHOLD_REASON_LINK_LOST;
            ctx->pendingTakeoffUntilMs = 0U;
          }
          return;
        }
        ctx->pendingTakeoffUntilMs = 0U;
        ctx->groundZ = isfinite(state->position.z) ? fmaxf(0.0f, state->position.z) : 0.0f;
        ctx->takeoffTargetZ = clampf(ctx->groundZ + POSHOLD_TAKEOFF_HEIGHT_M,
                                     0.40f, POSHOLD_MAX_HEIGHT_M);
        ctx->targetZ = ctx->groundZ;
        ctx->holdX = state->position.x;
        ctx->holdY = state->position.y;
        ctx->xyLocked = false;
        ctx->xyMoving = false;
        ctx->xyBraking = false;
        enterPhase(ctx, POSHOLD_PHASE_SPINUP, POSHOLD_REASON_NONE, nowMs);
        setpoint->mode.z = modeDisable;
        setpoint->mode.x = modeDisable;
        setpoint->mode.y = modeDisable;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
        setpoint->mode.yaw = modeVelocity;
        setpoint->thrust = POSHOLD_SPINUP_THRUST_START;
      }
      return;
    }

    case POSHOLD_PHASE_SPINUP: {
      if (!input->tofAlive) {
        enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_TOF_DEAD, nowMs);
        return;
      }
      if (!input->tofEkfFresh) {
        enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_TOF_STALE, nowMs);
        return;
      }
      if (fabsf(state->attitude.roll) > POSHOLD_MAX_SPINUP_TILT_DEG ||
          fabsf(state->attitude.pitch) > POSHOLD_MAX_SPINUP_TILT_DEG) {
        enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_TILT_EXCESSIVE, nowMs);
        return;
      }

      uint32_t elapsed = nowMs - ctx->phaseStartMs;
      if (elapsed >= POSHOLD_SPINUP_DURATION_MS) {
        ctx->groundZ = isfinite(state->position.z) ? fmaxf(0.0f, state->position.z) : 0.0f;
        ctx->takeoffTargetZ = clampf(ctx->groundZ + POSHOLD_TAKEOFF_HEIGHT_M,
                                     0.40f, POSHOLD_MAX_HEIGHT_M);
        ctx->targetZ = ctx->groundZ;
        ctx->xyLocked = false;
        enterPhase(ctx, POSHOLD_PHASE_TAKEOFF, POSHOLD_REASON_NONE, nowMs);
        setpoint->mode.z = modeAbs;
        setpoint->position.z = ctx->targetZ;
        setpoint->mode.x = modeDisable;
        setpoint->mode.y = modeDisable;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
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
      const bool airborne = (state->position.z >= ctx->groundZ + POSHOLD_AIRBORNE_DELTA_Z_M);

      const bool tofOkNow = airborne ? (input->tofAlive && input->tofValidFresh)
                                     : (input->tofAlive && input->tofEkfFresh);
      if (!tofOkNow) {
        ctx->targetZ = state->position.z;
        enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_TOF_STALE, nowMs);
        setpoint->mode.z = modeVelocity;
        setpoint->velocity.z = -POSHOLD_LAND_SPEED_MS;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
        setpoint->mode.yaw = modeVelocity;
        return;
      }

      if (!airborne && elapsed >= POSHOLD_TAKEOFF_TIMEOUT_MS) {
        enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_TAKEOFF_TIMEOUT, nowMs);
        return;
      }

      ctx->targetZ += POSHOLD_TAKEOFF_SPEED_MS * dt;
      if (ctx->targetZ > ctx->takeoffTargetZ) {
        ctx->targetZ = ctx->takeoffTargetZ;
      }
      ctx->targetZ = clampf(ctx->targetZ, ctx->groundZ, POSHOLD_MAX_HEIGHT_M);

      setpoint->mode.z = modeAbs;
      setpoint->position.z = ctx->targetZ;
      setpoint->mode.yaw = modeVelocity;
      setpoint->attitudeRate.yaw = 0.0f;

      if (airborne && input->flowAlive) {
        if (!ctx->xyLocked) {
          ctx->holdX = state->position.x;
          ctx->holdY = state->position.y;
          ctx->xyLocked = true;
        }
        setpoint->mode.x = modeAbs;
        setpoint->mode.y = modeAbs;
        setpoint->position.x = ctx->holdX;
        setpoint->position.y = ctx->holdY;
      } else {
        setpoint->mode.x = modeDisable;
        setpoint->mode.y = modeDisable;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
        setpoint->attitude.roll = 0.0f;
        setpoint->attitude.pitch = 0.0f;
      }

      const bool rampDone = (ctx->targetZ >= ctx->takeoffTargetZ - 0.01f);
      const bool reachedHeight = (fabsf(state->position.z - ctx->takeoffTargetZ) <= POSHOLD_TAKEOFF_DONE_ERR_M);
      if (airborne && rampDone && (reachedHeight || elapsed >= POSHOLD_TAKEOFF_SETTLE_MS)) {
        if (!ctx->xyLocked) {
          ctx->holdX = state->position.x;
          ctx->holdY = state->position.y;
          ctx->xyLocked = true;
        }
        ctx->xyMoving = false;
        ctx->xyBraking = false;
        enterPhase(ctx, POSHOLD_PHASE_HOVER, POSHOLD_REASON_NONE, nowMs);
      }
      return;
    }

    case POSHOLD_PHASE_HOVER: {
      if (!input->tofAlive || !input->tofValidFresh) {
        ctx->targetZ = state->position.z;
        enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_TOF_STALE, nowMs);
        setpoint->mode.z = modeVelocity;
        setpoint->velocity.z = -POSHOLD_LAND_SPEED_MS;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
        setpoint->mode.yaw = modeVelocity;
        return;
      }

      if (climbNorm > POSHOLD_Z_DEADZONE) {
        float scale = (climbNorm - POSHOLD_Z_DEADZONE) / (1.0f - POSHOLD_Z_DEADZONE);
        ctx->targetZ += scale * POSHOLD_CLIMB_RATE_MAX_MS * dt;
        ctx->nearGroundDescendStartMs = 0U;
      } else if (climbNorm < -POSHOLD_Z_DEADZONE) {
        float scale = (-climbNorm - POSHOLD_Z_DEADZONE) / (1.0f - POSHOLD_Z_DEADZONE);
        ctx->targetZ -= scale * POSHOLD_DESCENT_RATE_MAX_MS * dt;

        if (climbNorm <= POSHOLD_LAND_STICK_THRESHOLD &&
            state->position.z <= POSHOLD_NEAR_GROUND_Z_M) {
          if (ctx->nearGroundDescendStartMs == 0U) {
            ctx->nearGroundDescendStartMs = nowMs;
          } else if ((nowMs - ctx->nearGroundDescendStartMs) >= POSHOLD_LAND_STICK_CONFIRM_MS) {
            enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_MANUAL_LAND, nowMs);
            setpoint->mode.z = modeAbs;
            setpoint->position.z = ctx->targetZ;
            setpoint->mode.roll = modeAbs;
            setpoint->mode.pitch = modeAbs;
            setpoint->mode.yaw = modeVelocity;
            return;
          }
        } else {
          ctx->nearGroundDescendStartMs = 0U;
        }
      } else {
        ctx->nearGroundDescendStartMs = 0U;
      }

      ctx->targetZ = clampf(ctx->targetZ, 0.08f, POSHOLD_MAX_HEIGHT_M);
      setpoint->mode.z = modeAbs;
      setpoint->position.z = ctx->targetZ;

      if (!input->flowAlive) {
        ctx->xyLocked = false;
        ctx->xyMoving = false;
        ctx->xyBraking = false;
        ctx->reason = POSHOLD_REASON_FLOW_STALE;
        setpoint->mode.x = modeDisable;
        setpoint->mode.y = modeDisable;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
        setpoint->attitude.roll = 0.0f;
        setpoint->attitude.pitch = 0.0f;
      } else {
        const bool stickActive = (fabsf(bodyVxNorm) > POSHOLD_XY_DEADZONE ||
                                  fabsf(bodyVyNorm) > POSHOLD_XY_DEADZONE);
        if (stickActive) {
          ctx->xyMoving = true;
          ctx->xyBraking = false;
          ctx->xyBrakeStartMs = 0U;
          setpoint->mode.x = modeVelocity;
          setpoint->mode.y = modeVelocity;
          setpoint->velocity_body = true;
          setpoint->velocity.x = bodyVxNorm * POSHOLD_XY_VEL_MAX_MS;
          setpoint->velocity.y = bodyVyNorm * POSHOLD_XY_VEL_MAX_MS;
        } else if (ctx->xyMoving) {
          if (!ctx->xyBraking) {
            ctx->xyBraking = true;
            ctx->xyBrakeStartMs = nowMs;
          }
          float horizSpeed = hypotf(state->velocity.x, state->velocity.y);
          if (horizSpeed <= POSHOLD_XY_BRAKE_SPEED_MS ||
              (nowMs - ctx->xyBrakeStartMs) >= POSHOLD_XY_BRAKE_MAX_MS) {
            ctx->holdX = state->position.x;
            ctx->holdY = state->position.y;
            ctx->xyLocked = true;
            ctx->xyMoving = false;
            ctx->xyBraking = false;
            setpoint->mode.x = modeAbs;
            setpoint->mode.y = modeAbs;
            setpoint->position.x = ctx->holdX;
            setpoint->position.y = ctx->holdY;
          } else {
            setpoint->mode.x = modeVelocity;
            setpoint->mode.y = modeVelocity;
            setpoint->velocity_body = true;
            setpoint->velocity.x = 0.0f;
            setpoint->velocity.y = 0.0f;
          }
        } else {
          if (!ctx->xyLocked) {
            ctx->holdX = state->position.x;
            ctx->holdY = state->position.y;
            ctx->xyLocked = true;
          }
          setpoint->mode.x = modeAbs;
          setpoint->mode.y = modeAbs;
          setpoint->position.x = ctx->holdX;
          setpoint->position.y = ctx->holdY;
        }
      }

      setpoint->mode.yaw = modeVelocity;
      setpoint->attitudeRate.yaw = -yawRateDegS;
      return;
    }

    case POSHOLD_PHASE_LANDING: {
      uint32_t elapsed = nowMs - ctx->phaseStartMs;
      ctx->landingProtection = true;
      const bool tofUsable = (input->tofAlive && input->tofEkfFresh);

      if (tofUsable) {
        ctx->targetZ -= POSHOLD_LAND_SPEED_MS * dt;
        if (ctx->targetZ < 0.0f) {
          ctx->targetZ = 0.0f;
        }
        setpoint->mode.z = modeAbs;
        setpoint->position.z = ctx->targetZ;
      } else {
        setpoint->mode.z = modeVelocity;
        setpoint->velocity.z = -POSHOLD_LAND_SPEED_MS;
      }

      if (input->flowAlive && tofUsable &&
          state->position.z > 0.15f && ctx->xyLocked) {
        setpoint->mode.x = modeAbs;
        setpoint->mode.y = modeAbs;
        setpoint->position.x = ctx->holdX;
        setpoint->position.y = ctx->holdY;
      } else {
        setpoint->mode.x = modeDisable;
        setpoint->mode.y = modeDisable;
        setpoint->mode.roll = modeAbs;
        setpoint->mode.pitch = modeAbs;
        setpoint->attitude.roll = 0.0f;
        setpoint->attitude.pitch = 0.0f;
      }

      setpoint->mode.yaw = modeVelocity;
      setpoint->attitudeRate.yaw = 0.0f;

      bool touchdownNow = false;
      if (tofUsable) {
        touchdownNow = (state->position.z <= POSHOLD_TOUCHDOWN_Z_M &&
                        fabsf(state->velocity.z) <= POSHOLD_TOUCHDOWN_VZ_MAX_MS);
      } else {
        touchdownNow = (elapsed >= POSHOLD_TOF_STALE_LAND_MS);
      }

      if (touchdownNow) {
        if (ctx->touchdownStartMs == 0U) {
          ctx->touchdownStartMs = nowMs;
        }
      } else {
        ctx->touchdownStartMs = 0U;
      }

      const bool touchdownConfirmed =
          (ctx->touchdownStartMs != 0U &&
           (nowMs - ctx->touchdownStartMs) >= POSHOLD_TOUCHDOWN_CONFIRM_MS);
      const bool safetyTimeout = (elapsed >= POSHOLD_LAND_SAFETY_TIMEOUT_MS);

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
    case POSHOLD_REASON_NONE:            return "NONE";
    case POSHOLD_REASON_WRONG_MODE:      return "WRONG_MODE";
    case POSHOLD_REASON_ESTOP:           return "ESTOP";
    case POSHOLD_REASON_TUMBLED:         return "TUMBLED";
    case POSHOLD_REASON_MOTORS_LOCKED:   return "MOTORS_LOCKED";
    case POSHOLD_REASON_LOW_BATTERY:     return "LOW_BATTERY";
    case POSHOLD_REASON_TILT_EXCESSIVE:  return "TILT_EXCESSIVE";
    case POSHOLD_REASON_TOF_STALE:       return "TOF_STALE";
    case POSHOLD_REASON_FLOW_STALE:      return "FLOW_STALE";
    case POSHOLD_REASON_TAKEOFF_TIMEOUT: return "TAKEOFF_TIMEOUT";
    case POSHOLD_REASON_MANUAL_LAND:     return "MANUAL_LAND";
    case POSHOLD_REASON_LINK_LOST:       return "LINK_LOST";
    case POSHOLD_REASON_LANDED:          return "LANDED";
    case POSHOLD_REASON_TOF_DEAD:        return "TOF_DEAD";
    case POSHOLD_REASON_TOF_TOO_HIGH:    return "TOF_TOO_HIGH";
    default:                             return "UNKNOWN";
  }
}
