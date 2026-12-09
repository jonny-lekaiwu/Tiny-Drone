#include <math.h>
#include <string.h>

#include "poshold_state.h"

/* Tuned constants for Tiny-Drone POSHOLD (PX4 takeoff/land state design + 1:1 Crazyflie hover). */
#define POSHOLD_TAKEOFF_HEIGHT_M          0.50f
#define POSHOLD_MAX_HEIGHT_M              1.50f
#define POSHOLD_GROUND_TOF_MIN_M          0.00f
#define POSHOLD_GROUND_TOF_MAX_M          0.45f
#define POSHOLD_CLEAR_FLOOR_Z_M           0.038f
#define POSHOLD_CLEAR_FLOOR_RAW_MM        38
#define POSHOLD_AIRBORNE_DELTA_Z_M        0.08f
#define POSHOLD_NEAR_GROUND_Z_M           0.18f
#define POSHOLD_TOUCHDOWN_Z_M             0.075f
#define POSHOLD_TOUCHDOWN_VZ_MAX_MS       0.08f
#define POSHOLD_MAX_GROUND_TILT_DEG       12.0f
#define POSHOLD_MAX_SPINUP_TILT_DEG       15.0f
#define POSHOLD_MAX_LANDING_TILT_DEG      22.0f

#define POSHOLD_SPINUP_DURATION_MS        300U
#define POSHOLD_SPINUP_THRUST_START       6000.0f
#define POSHOLD_SPINUP_THRUST_END         18000.0f

#define POSHOLD_TAKEOFF_SPEED_MS          0.22f
#define POSHOLD_TAKEOFF_CAPTURE_BAND_M    0.045f
#define POSHOLD_TAKEOFF_TIMEOUT_MS        3800U
#define POSHOLD_TAKEOFF_SETTLE_MS         3200U
#define POSHOLD_TAKEOFF_DONE_ERR_M        0.050f

#define POSHOLD_CLIMB_RATE_MAX_MS         0.35f
#define POSHOLD_DESCENT_RATE_MAX_MS       0.25f
#define POSHOLD_LAND_SPEED_MS             0.18f
#define POSHOLD_LAND_FLARE_START_Z_M      0.25f
#define POSHOLD_LAND_FLARE_END_Z_M        0.09f
#define POSHOLD_LAND_FLARE_MIN_SPEED_MS   0.15f
#define POSHOLD_LAND_GROUND_BIAS_VZ_MS    0.18f
#define POSHOLD_LAND_XY_ABS_MIN_Z_M       0.075f
#define POSHOLD_LAND_XY_VEL_MIN_Z_M       0.024f
#define POSHOLD_LAND_XY_VEL_MIN_RAW_MM    24
#define POSHOLD_SPOOL_DOWN_Z_M            0.038f
#define POSHOLD_SPOOL_DOWN_TOF_M          0.035f
#define POSHOLD_SPOOL_DOWN_RAW_MM         35
#define POSHOLD_TOUCHDOWN_VZ_MIN_MS       (-0.24f)
#define POSHOLD_XY_VEL_MAX_MS             0.60f

#define POSHOLD_Z_DEADZONE                0.10f
#define POSHOLD_XY_DEADZONE               0.08f
#define POSHOLD_LAND_STICK_THRESHOLD      (-0.25f)
#define POSHOLD_LAND_STICK_CONFIRM_MS     300U
#define POSHOLD_TOUCHDOWN_CONFIRM_MS      120U
#define POSHOLD_TOF_STALE_LAND_MS         3000U
#define POSHOLD_LAND_SAFETY_TIMEOUT_MS    8000U
#define POSHOLD_XY_BRAKE_MIN_MS           220U
#define POSHOLD_XY_BRAKE_SETTLE_MS        100U
#define POSHOLD_XY_BRAKE_MAX_MS           1400U
#define POSHOLD_XY_BRAKE_SPEED_MS         0.08f
#define POSHOLD_XY_BRAKE_TILT_DEG         2.2f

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
  ctx->xyBrakeCalmStartMs = 0U;
  ctx->pendingTakeoffUntilMs = 0U;
  ctx->spinupActive = (phase == POSHOLD_PHASE_SPINUP);
  ctx->landingProtection = (phase == POSHOLD_PHASE_LANDING);
  ctx->touchdownSpoolActive = false;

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
  float yawRateDegS = linkStabilize ? 0.0f : input->yawRateDegS;

  switch (ctx->phase) {
    case POSHOLD_PHASE_GROUND: {
      ctx->spinupActive = false;
      ctx->landingProtection = false;
      ctx->touchdownSpoolActive = false;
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
        ctx->xyLockStartMs = 0U;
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
        ctx->targetZ = ctx->takeoffTargetZ;
        ctx->holdX = 0.0f;
        ctx->holdY = 0.0f;
        /* Keep xyLocked=false until clearOfFloor so EKF XY is continuously zeroed
         * while skids are still unweighting on a slightly tilted floor. */
        ctx->xyLocked = false;
        ctx->xyMoving = false;
        ctx->xyBraking = false;
        ctx->xyLockStartMs = 0U;
        enterPhase(ctx, POSHOLD_PHASE_TAKEOFF, POSHOLD_REASON_NONE, nowMs);
        setpoint->mode.z = modeVelocity;
        setpoint->velocity.z = 0.16f;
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
      /* Require real VL53L1X focal clearance (>=45mm, outside PMW3901 near-field
       * defocus zone) plus EKF Z rise so motor vibration on the ground (tof=0mm)
       * cannot prematurely lock XY or inject defocused ground-blur spikes. */
      const bool tofClearOfFloor =
          input->tofAlive &&
          (input->tofRawMm >= POSHOLD_CLEAR_FLOOR_RAW_MM ||
           input->tofHeightM >= POSHOLD_CLEAR_FLOOR_Z_M);
      const bool clearOfFloor =
          tofClearOfFloor && (state->position.z >= ctx->groundZ + 0.030f);
      const bool airborne = (state->position.z >= ctx->groundZ + POSHOLD_AIRBORNE_DELTA_Z_M);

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

      if (!airborne && elapsed >= POSHOLD_TAKEOFF_TIMEOUT_MS) {
        enterPhase(ctx, POSHOLD_PHASE_GROUND, POSHOLD_REASON_TAKEOFF_TIMEOUT, nowMs);
        return;
      }

      ctx->targetZ = ctx->takeoffTargetZ;
      if (state->position.z < ctx->takeoffTargetZ - POSHOLD_TAKEOFF_CAPTURE_BAND_M) {
        const float climbRamp = clampf((float)elapsed / 280.0f, 0.0f, 1.0f);
        float climbVel = 0.16f + climbRamp * (POSHOLD_TAKEOFF_SPEED_MS - 0.16f);
        const float remZ = ctx->takeoffTargetZ - state->position.z;
        if (remZ < 0.10f) {
          const float slowFrac = clampf(
              (remZ - POSHOLD_TAKEOFF_CAPTURE_BAND_M) /
                  (0.10f - POSHOLD_TAKEOFF_CAPTURE_BAND_M),
              0.0f, 1.0f);
          climbVel = 0.11f + slowFrac * (climbVel - 0.11f);
        }
        setpoint->mode.z = modeVelocity;
        setpoint->velocity.z = climbVel;
      } else {
        setpoint->mode.z = modeAbs;
        setpoint->position.z = ctx->takeoffTargetZ;
      }
      setpoint->mode.yaw = modeVelocity;
      setpoint->attitudeRate.yaw = 0.0f;

      /* Dedicated vertical climb to (holdX=0, holdY=0): ignore right-stick XY
       * inputs during automatic takeoff so accidental palm/bezel contact on the
       * phone screen (observed in 201719-201912.csv) cannot bank mid-climb. */
      if (clearOfFloor && input->flowAlive) {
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
        setpoint->attitude.roll = 0.0f;
        setpoint->attitude.pitch = 0.0f;
      }

      const bool reachedHeight = (fabsf(state->position.z - ctx->takeoffTargetZ) <= POSHOLD_TAKEOFF_DONE_ERR_M);
      if (airborne && (reachedHeight || elapsed >= POSHOLD_TAKEOFF_SETTLE_MS)) {
        if (!ctx->xyLocked) {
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
            latchCurrentXYForLanding(ctx, state);
            enterPhase(ctx, POSHOLD_PHASE_LANDING, POSHOLD_REASON_MANUAL_LAND, nowMs);
            setpoint->mode.z = modeVelocity;
            setpoint->velocity.z = -POSHOLD_LAND_FLARE_MIN_SPEED_MS;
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
          ctx->xyLocked = false;
          ctx->xyMoving = true;
          ctx->xyBraking = false;
          ctx->xyBrakeStartMs = 0U;
          ctx->xyBrakeCalmStartMs = 0U;
          ctx->xyLockStartMs = 0U;
          setpoint->mode.x = modeVelocity;
          setpoint->mode.y = modeVelocity;
          setpoint->velocity_body = true;
          setpoint->velocity.x = bodyVxNorm * POSHOLD_XY_VEL_MAX_MS;
          setpoint->velocity.y = bodyVyNorm * POSHOLD_XY_VEL_MAX_MS;
        } else if (ctx->xyMoving) {
          if (!ctx->xyBraking) {
            ctx->xyBraking = true;
            ctx->xyBrakeStartMs = nowMs;
            ctx->xyBrakeCalmStartMs = 0U;
          }
          const uint32_t brakeElapsedMs = nowMs - ctx->xyBrakeStartMs;
          const float horizSpeed = hypotf(state->velocity.x, state->velocity.y);
          const bool levelCalm =
              isfinite(state->attitude.roll) && isfinite(state->attitude.pitch) &&
              fabsf(state->attitude.roll) <= POSHOLD_XY_BRAKE_TILT_DEG &&
              fabsf(state->attitude.pitch) <= POSHOLD_XY_BRAKE_TILT_DEG &&
              horizSpeed <= POSHOLD_XY_BRAKE_SPEED_MS;
          if (levelCalm) {
            if (ctx->xyBrakeCalmStartMs == 0U) {
              ctx->xyBrakeCalmStartMs = nowMs;
            }
          } else {
            ctx->xyBrakeCalmStartMs = 0U;
          }
          const bool settled =
              (brakeElapsedMs >= POSHOLD_XY_BRAKE_MIN_MS) &&
              (ctx->xyBrakeCalmStartMs != 0U) &&
              ((nowMs - ctx->xyBrakeCalmStartMs) >= POSHOLD_XY_BRAKE_SETTLE_MS);
          if (settled || brakeElapsedMs >= POSHOLD_XY_BRAKE_MAX_MS) {
            ctx->holdX = state->position.x;
            ctx->holdY = state->position.y;
            ctx->xyLocked = true;
            ctx->xyLockStartMs = nowMs;
            ctx->xyMoving = false;
            ctx->xyBraking = false;
            ctx->xyBrakeCalmStartMs = 0U;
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
            ctx->xyLockStartMs = nowMs;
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
      /* Immediate tip-over / obstacle-snag motor cutoff during landing descent
       * (well above the 12 deg POSHOLD attitude limit): prevents a clipped skid
       * from spinning an opposing motor at 65535 until full 170 deg inversion. */
      if (!isfinite(state->attitude.roll) || !isfinite(state->attitude.pitch) ||
          fabsf(state->attitude.roll) > POSHOLD_MAX_LANDING_TILT_DEG ||
          fabsf(state->attitude.pitch) > POSHOLD_MAX_LANDING_TILT_DEG) {
        enterPhase(ctx, POSHOLD_PHASE_ESTOP, POSHOLD_REASON_TUMBLED, nowMs);
        zeroSetpoint(setpoint);
        return;
      }
      uint32_t elapsed = nowMs - ctx->phaseStartMs;
      ctx->landingProtection = true;
      const bool tofUsable = (input->tofAlive && input->tofEkfFresh);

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
        if (elapsed < 350U && controlZ > POSHOLD_LAND_FLARE_END_Z_M) {
          const float entryRamp = (float)elapsed / 350.0f;
          descentSpeed *= (0.20f + 0.80f * entryRamp);
        }
        setpoint->mode.z = modeVelocity;
        setpoint->velocity.z = -descentSpeed;
      } else {
        ctx->touchdownSpoolActive = false;
        setpoint->mode.z = modeVelocity;
        setpoint->velocity.z = -POSHOLD_LAND_SPEED_MS;
      }

      const bool flowQualityOk = (input->flowSqual == 0U || input->flowSqual >= 22U);
      if (input->flowAlive && tofUsable && !ctx->touchdownSpoolActive &&
          landingControlZ > POSHOLD_LAND_XY_ABS_MIN_Z_M && ctx->xyLocked) {
        /* Upper & mid descent (>7.5cm): hold exact horizontal spot below start of landing. */
        setpoint->mode.x = modeAbs;
        setpoint->mode.y = modeAbs;
        setpoint->position.x = ctx->holdX;
        setpoint->position.y = ctx->holdY;
      } else if (input->flowAlive && tofUsable &&
                 (flowQualityOk || ctx->touchdownSpoolActive ||
                  landingControlZ <= POSHOLD_LAND_XY_VEL_MIN_Z_M ||
                  input->tofRawMm <= POSHOLD_LAND_XY_VEL_MIN_RAW_MM)) {
        /* Ground-effect cushion & touchdown spool-down (<=7.5cm): stay in modeVelocity(0,0)
         * so controller_pid never wipes pidVX/pidVY learned hover trim while airborne.
         * Above 2.4cm actively brakes lateral cushion drift; <=2.4cm / spool-down holds
         * pure learned trim angle (zScale=0) with zero defocused near-floor flow kicks. */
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
        /* Guard against floor-tap EKF Z bounce (seen in 194340.csv): sustained
         * <=28mm laser range after >=600ms of landing confirms physical floor rest. */
        const bool tofSolidFloor =
            !directFloorContact &&
            (elapsed >= 600U) &&
            (input->tofRawMm >= 0 && input->tofRawMm <= 28) &&
            (input->tofHeightM <= 0.028f);
        const bool blockedLowSurface =
            !directFloorContact && !tofSolidFloor &&
            (state->position.z <= 0.055f) &&
            (input->tofHeightM <= 0.055f) &&
            (fabsf(state->velocity.z) <= 0.03f);
        touchdownNow = directFloorContact || tofSolidFloor || blockedLowSurface;
        if (blockedLowSurface) {
          requiredConfirmMs = 800U;
        } else if (tofSolidFloor) {
          requiredConfirmMs = 260U;
        }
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
            ((requiredConfirmMs > POSHOLD_TOUCHDOWN_CONFIRM_MS) ? 45U : 15U);
        if (tofUsable && contactMs >= spoolDelayMs) {
          ctx->touchdownSpoolActive = true;
        }
      } else {
        ctx->touchdownStartMs = 0U;
        if (!tofUsable || state->position.z > 0.06f) {
          ctx->touchdownSpoolActive = false;
        }
      }

      const bool touchdownConfirmed =
          (ctx->touchdownStartMs != 0U &&
           (nowMs - ctx->touchdownStartMs) >= requiredConfirmMs);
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
