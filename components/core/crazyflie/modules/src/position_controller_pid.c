/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * ESP-Drone Firmware
 *
 * Copyright 2019-2020  Espressif Systems (Shanghai)
 * Copyright (C) 2016 Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 * position_estimator_pid.c: PID-based implementation of the position controller
 */

#include <math.h>
#include "num.h"

#include "commander.h"
#include "log.h"
#include "param.h"
#include "pid.h"
#include "filter.h"
#include "num.h"
#include "position_controller.h"
#include "position_estimator.h"
#include "crtp_commander.h"
#define DEBUG_MODULE "POSITION_CONTROLLER"
#include "debug_cf.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct pidInit_s {
  float kp;
  float ki;
  float kd;
};

struct pidAxis_s {
  PidObject pid;

  struct pidInit_s init;
    stab_mode_t previousMode;
  float setpoint;

  float output;
};

struct this_s {
  struct pidAxis_s pidVX;
  struct pidAxis_s pidVY;
  struct pidAxis_s pidVZ;

  struct pidAxis_s pidX;
  struct pidAxis_s pidY;
  struct pidAxis_s pidZ;
  struct pidAxis_s pidZBaro;

  uint16_t thrustBase; // approximate throttle needed when in perfect hover. More weight/older battery can use a higher value
  uint16_t thrustMin;  // Minimum thrust value to output
};

// Maximum roll/pitch angle permited
static float rpLimit  = 20;
static float rpLimitOverhead = 1.10f;
// Velocity maximums
static float xyVelMax = 1.0f;
static float zVelMax  = 1.0f;
static float velMaxOverhead = 1.10f;
static const float thrustScale = 1000.0f;
static bool baroHeightHoldActive = false;
static float baroHeightSetpoint = 0.0f;
static volatile bool verticalResetRequested = false;
static volatile bool verticalLandingProtection = false;
static volatile bool verticalDescentThrustLimit = false;
static bool verticalLandingProtectionApplied = false;
static uint16_t verticalTakeoverBlendSteps = 0;
static float verticalTakeoverInitialVelocity = 0.0f;
static lpf2pData posholdVelDerivFilterX;
static lpf2pData posholdVelDerivFilterY;
static bool posholdVelDerivFilterInited = false;
static bool posholdVelDerivValid = false;
static float posholdPrevBodyVx = 0.0f;
static float posholdPrevBodyVy = 0.0f;
static uint16_t posholdTakeoffRampSteps = 0U;
static volatile bool posholdLandingActive = false;
static volatile bool posholdTouchdownSpoolActive = false;
static bool posholdLandingApplied = false;
static bool posholdTouchdownSpoolApplied = false;
static float posholdLastAirborneThrust = 0.0f;
static float posholdLandingCeiling = 0.0f;

#define POSHOLD_VEL_DERIV_LPF_HZ 6.0f
#define POSHOLD_VEL_MEAS_KD      0.75f
#define POSHOLD_RP_LIMIT_DEG     12.0f
#define POSHOLD_TAKEOFF_RAMP_STEPS 16U
#define POSHOLD_SPOOL_DOWN_RATE_PER_S    28000.0f
#define POSHOLD_LANDING_MAX_MARGIN       1200.0f

#define VERTICAL_TAKEOVER_BLEND_STEPS 60U

void positionControllerRequestVerticalReset(uint16_t takeoverThrust)
{
  /* Kept in the API for compatibility. Manual collective is deliberately not
   * inherited by altitude hold; only vertical velocity is blended. */
  (void)takeoverThrust;
  verticalResetRequested = true;
}

void positionControllerSetVerticalLandingProtection(bool enabled)
{
  verticalLandingProtection = enabled;
}

void positionControllerSetVerticalDescentThrustLimit(bool enabled)
{
  verticalDescentThrustLimit = enabled;
}

void positionControllerSetPosHoldLanding(bool landingActive, bool spoolDownActive)
{
  posholdLandingActive = landingActive;
  posholdTouchdownSpoolActive = landingActive && spoolDownActive;
}

#define DT (float)(1.0f/POSITION_RATE)
#define POSITION_LPF_CUTOFF_FREQ 20.0f
#define POSITION_LPF_ENABLE true

#ifndef UNIT_TEST
static struct this_s this = {
  .pidVX = {
    .init = {
      .kp = 25.0f,
      .ki = 1.0f,
      .kd = 0.0f,
    },
    .pid.dt = DT,
  },

  .pidVY = {
    .init = {
      .kp = 25.0f,
      .ki = 1.0f,
      .kd = 0.0f,
    },
    .pid.dt = DT,
  },

  .pidVZ = {
    .init = {
      .kp = 22,
      .ki = 15,
      .kd = 0,
    },
    .pid.dt = DT,
  },

  .pidX = {
    .init = {
      .kp = 1.9f,
      .ki = 0.1f,
      .kd = 0,
    },
    .pid.dt = DT,
  },

  .pidY = {
    .init = {
      .kp = 1.9f,
      .ki = 0.1f,
      .kd = 0,
    },
    .pid.dt = DT,
  },

  .pidZ = {
    .init = {
      .kp = 1.6f,
      .ki = 0.5,
      .kd = 0,
    },
    .pid.dt = DT,
  },

  .pidZBaro = {
    .init = {
      .kp = 0.8f,
      .ki = 0.05f,
      .kd = 0.0f,
    },
    .pid.dt = DT,
  },

//thrustBase should just lift the drone
#ifdef CONFIG_MOTOR_BRUSHED_715
 // #ifdef CONFIG_TARGET_TINY_DRONE_V1_0
  .thrustBase = 40000,
  .thrustMin  = 8000,
  // #else
  // .thrustBase = 36000,
  // .thrustMin  = 20000,
  // #endif
#else
  .thrustBase = 24000,
  .thrustMin  = 5000,
#endif

};
#endif

/* Manual thrust remains direct. Closed-loop altitude modes share the
 * calibrated controller base, while pure ALTHOLD receives a small additional
 * feed-forward term only when a downward velocity is requested. */
#define ALTHOLD_DESCENT_FEED_FORWARD 680U//2600
#define ALTHOLD_DESCENT_MAX_POSITIVE_COMPENSATION 2600U
#define ALTHOLD_LANDING_THRUST_MARGIN 2000U

static uint16_t getActiveThrustBase(void)
{
  return this.thrustBase;
}

void positionControllerInit()
{
  pidInit(&this.pidX.pid, this.pidX.setpoint, this.pidX.init.kp, this.pidX.init.ki, this.pidX.init.kd,
      this.pidX.pid.dt, POSITION_RATE, POSITION_LPF_CUTOFF_FREQ, POSITION_LPF_ENABLE);
  pidInit(&this.pidY.pid, this.pidY.setpoint, this.pidY.init.kp, this.pidY.init.ki, this.pidY.init.kd,
      this.pidY.pid.dt, POSITION_RATE, POSITION_LPF_CUTOFF_FREQ, POSITION_LPF_ENABLE);
  pidInit(&this.pidZ.pid, this.pidZ.setpoint, this.pidZ.init.kp, this.pidZ.init.ki, this.pidZ.init.kd,
      this.pidZ.pid.dt, POSITION_RATE, POSITION_LPF_CUTOFF_FREQ, POSITION_LPF_ENABLE);

  pidInit(&this.pidVX.pid, this.pidVX.setpoint, this.pidVX.init.kp, this.pidVX.init.ki, this.pidVX.init.kd,
      this.pidVX.pid.dt, POSITION_RATE, POSITION_LPF_CUTOFF_FREQ, POSITION_LPF_ENABLE);
  pidInit(&this.pidVY.pid, this.pidVY.setpoint, this.pidVY.init.kp, this.pidVY.init.ki, this.pidVY.init.kd,
      this.pidVY.pid.dt, POSITION_RATE, POSITION_LPF_CUTOFF_FREQ, POSITION_LPF_ENABLE);
  pidInit(&this.pidVZ.pid, this.pidVZ.setpoint, this.pidVZ.init.kp, this.pidVZ.init.ki, this.pidVZ.init.kd,
      this.pidVZ.pid.dt, POSITION_RATE, POSITION_LPF_CUTOFF_FREQ, POSITION_LPF_ENABLE);
  pidInit(&this.pidZBaro.pid, this.pidZBaro.setpoint, this.pidZBaro.init.kp,
      this.pidZBaro.init.ki, this.pidZBaro.init.kd, this.pidZBaro.pid.dt,
      POSITION_RATE, POSITION_LPF_CUTOFF_FREQ, POSITION_LPF_ENABLE);
  pidSetIntegralLimit(&this.pidZBaro.pid, 0.25f);
  DEBUG_PRINTI("thrustBase = %d,thrustMin  = %d",this.thrustBase,this.thrustMin);
}

static float runPid(float input, struct pidAxis_s *axis, float setpoint, float dt) {
  axis->setpoint = setpoint;

  pidSetDesired(&axis->pid, axis->setpoint);
  return pidUpdate(&axis->pid, input, true);
}

void positionController(float* thrust, attitude_t *attitude, setpoint_t *setpoint,
                                                             const state_t *state)
{
  /* 1:1 Crazyflie body-frame position & velocity controller for POSHOLD_MODE only.
   * STABILIZE, ALTHOLD, and POSSET continue through the original path below unchanged. */
  if (get_flight_mode() == POSHOLD_MODE) {
    if (posholdLandingActive && !posholdLandingApplied) {
      /* Preserve pidVZ integral on HOVER -> LANDING so battery-compensated
       * hover thrust (~44000 at 3.38V) supports a gentle controlled flare
       * instead of dropping abruptly to thrustBase (40000). */
      pidReset(&this.pidZ.pid);
      const float baseHover = (posholdLastAirborneThrust > (float)this.thrustBase)
                                  ? posholdLastAirborneThrust
                                  : (float)this.thrustBase;
      posholdLandingCeiling = constrain(baseHover + POSHOLD_LANDING_MAX_MARGIN,
                                        (float)this.thrustBase, 58000.0f);
      posholdLandingApplied = true;
      posholdTouchdownSpoolApplied = false;
    } else if (!posholdLandingActive) {
      posholdLandingApplied = false;
      posholdTouchdownSpoolApplied = false;
    }

    /* Tuned for Tiny-Drone camera airframe (identified ~220 ms attitude lag):
     * - Outer pos: kp=1.25, ki=0.0 (eliminates 0.8 Hz pendulum limit cycle & circular drift)
     * - Inner vel: kp=14.5, ki=1.0 (iLimit=4.0 deg) + 6 Hz derivative-on-measurement kd=0.75 */
    if (!posholdVelDerivFilterInited) {
      lpf2pInit(&posholdVelDerivFilterX, POSITION_RATE, POSHOLD_VEL_DERIV_LPF_HZ);
      lpf2pInit(&posholdVelDerivFilterY, POSITION_RATE, POSHOLD_VEL_DERIV_LPF_HZ);
      posholdVelDerivFilterInited = true;
    }
    this.pidX.pid.kp = 1.25f;
    this.pidX.pid.ki = 0.0f;
    this.pidY.pid.kp = 1.25f;
    this.pidY.pid.ki = 0.0f;
    this.pidVX.pid.kp = 14.5f;
    this.pidVX.pid.ki = 1.0f;
    this.pidVX.pid.kd = 0.0f;
    this.pidVX.pid.iLimit = 4.0f;
    this.pidVY.pid.kp = 14.5f;
    this.pidVY.pid.ki = 1.0f;
    this.pidVY.pid.kd = 0.0f;
    this.pidVY.pid.iLimit = 4.0f;

    this.pidX.pid.outputLimit = xyVelMax * velMaxOverhead;
    this.pidY.pid.outputLimit = xyVelMax * velMaxOverhead;
    this.pidZ.pid.outputLimit = fmaxf(zVelMax, 0.5f) * velMaxOverhead;

    float cosyaw = cosf(state->attitude.yaw * (float)M_PI / 180.0f);
    float sinyaw = sinf(state->attitude.yaw * (float)M_PI / 180.0f);

    float setp_body_x = setpoint->position.x * cosyaw + setpoint->position.y * sinyaw;
    float setp_body_y = -setpoint->position.x * sinyaw + setpoint->position.y * cosyaw;

    float state_body_x = state->position.x * cosyaw + state->position.y * sinyaw;
    float state_body_y = -state->position.x * sinyaw + state->position.y * cosyaw;

    float globalvx = setpoint->velocity.x;
    float globalvy = setpoint->velocity.y;

    Axis3f setpoint_velocity;
    setpoint_velocity.x = setpoint->velocity.x;
    setpoint_velocity.y = setpoint->velocity.y;
    setpoint_velocity.z = setpoint->velocity.z;

    if (setpoint->mode.x == modeAbs) {
      setpoint_velocity.x = runPid(state_body_x, &this.pidX, setp_body_x, DT);
    } else if (!setpoint->velocity_body) {
      setpoint_velocity.x = globalvx * cosyaw + globalvy * sinyaw;
    }
    if (setpoint->mode.y == modeAbs) {
      setpoint_velocity.y = runPid(state_body_y, &this.pidY, setp_body_y, DT);
    } else if (!setpoint->velocity_body) {
      setpoint_velocity.y = globalvy * cosyaw - globalvx * sinyaw;
    }
    if (setpoint->mode.z == modeAbs) {
      setpoint_velocity.z = runPid(state->position.z, &this.pidZ, setpoint->position.z, DT);
    }

    this.pidVX.pid.outputLimit = POSHOLD_RP_LIMIT_DEG * rpLimitOverhead;
    this.pidVY.pid.outputLimit = POSHOLD_RP_LIMIT_DEG * rpLimitOverhead;
    this.pidVZ.pid.outputLimit = (UINT16_MAX / 2 / thrustScale);

    float state_body_vx = state->velocity.x * cosyaw + state->velocity.y * sinyaw;
    float state_body_vy = -state->velocity.x * sinyaw + state->velocity.y * cosyaw;

    float dvxFilt = 0.0f;
    float dvyFilt = 0.0f;
    if (posholdVelDerivValid && isfinite(state_body_vx) && isfinite(state_body_vy)) {
      const float rawDvx = constrain((state_body_vx - posholdPrevBodyVx) / DT, -6.0f, 6.0f);
      const float rawDvy = constrain((state_body_vy - posholdPrevBodyVy) / DT, -6.0f, 6.0f);
      dvxFilt = lpf2pApply(&posholdVelDerivFilterX, rawDvx);
      dvyFilt = lpf2pApply(&posholdVelDerivFilterY, rawDvy);
      if (!isfinite(dvxFilt)) dvxFilt = 0.0f;
      if (!isfinite(dvyFilt)) dvyFilt = 0.0f;
    } else {
      lpf2pInit(&posholdVelDerivFilterX, POSITION_RATE, POSHOLD_VEL_DERIV_LPF_HZ);
      lpf2pInit(&posholdVelDerivFilterY, POSITION_RATE, POSHOLD_VEL_DERIV_LPF_HZ);
      posholdVelDerivFilterInited = true;
      posholdVelDerivValid = true;
    }
    posholdPrevBodyVx = state_body_vx;
    posholdPrevBodyVy = state_body_vy;

    float vxOut = runPid(state_body_vx, &this.pidVX, setpoint_velocity.x, DT) -
                  POSHOLD_VEL_MEAS_KD * dvxFilt;
    float vyOut = runPid(state_body_vy, &this.pidVY, setpoint_velocity.y, DT) -
                  POSHOLD_VEL_MEAS_KD * dvyFilt;

    float rpLimitNow = POSHOLD_RP_LIMIT_DEG;
    if (posholdLandingActive && state->position.z < 0.10f) {
      /* Compensate kalman_core z_g=0.10m optical-flow clamp below 10cm while
       * preserving learned pidVX/pidVY integral level trim. */
      const float zScale = constrain(state->position.z / 0.10f, 0.45f, 1.0f);
      const float vxTrim = this.pidVX.pid.integ * this.pidVX.pid.ki;
      const float vyTrim = this.pidVY.pid.integ * this.pidVY.pid.ki;
      vxOut = vxTrim + (vxOut - vxTrim) * zScale;
      vyOut = vyTrim + (vyOut - vyTrim) * zScale;
      rpLimitNow = 4.5f;
    }

    attitude->pitch = -vxOut;
    attitude->roll  = -vyOut;

    attitude->roll  = constrain(attitude->roll,  -rpLimitNow, rpLimitNow);
    attitude->pitch = constrain(attitude->pitch, -rpLimitNow, rpLimitNow);

    if (posholdLandingActive && state->position.z <= 0.095f &&
        state->velocity.z > -0.10f && !posholdTouchdownSpoolActive) {
      /* Bleed ground-effect float (<9.5cm) smoothly so the drone sinks through
       * the air cushion in ~0.45s instead of floating sideways for ~1.7s. */
      this.pidVZ.pid.integ = constrain(this.pidVZ.pid.integ - 0.45f * DT,
                                       -this.pidVZ.pid.iLimit,
                                       this.pidVZ.pid.iLimit);
    }
    float thrustRaw = runPid(state->velocity.z, &this.pidVZ, setpoint_velocity.z, DT);
    float commandedThrust = thrustRaw * thrustScale + (float)getActiveThrustBase();
    if (commandedThrust < (float)this.thrustMin) {
      commandedThrust = (float)this.thrustMin;
    }
    if (commandedThrust > (float)UINT16_MAX) {
      commandedThrust = (float)UINT16_MAX;
    }
    *thrust = commandedThrust;

    if (posholdTakeoffRampSteps > 0U && !posholdLandingActive) {
      const float progress =
          (float)(POSHOLD_TAKEOFF_RAMP_STEPS + 1U - posholdTakeoffRampSteps) /
          (float)POSHOLD_TAKEOFF_RAMP_STEPS;
      const float rampCeiling = 32000.0f + progress * (54000.0f - 32000.0f);
      if (*thrust > rampCeiling) {
        *thrust = rampCeiling;
      }
      posholdTakeoffRampSteps--;
    }

    if (posholdLandingActive) {
      if (posholdTouchdownSpoolActive) {
        if (!posholdTouchdownSpoolApplied) {
          /* Lock ceiling to current ground-cushion-adapted thrust and ramp down
           * smoothly (-20000/s) for soft weight transfer with zero rebound. */
          if (posholdLandingCeiling > *thrust) {
            posholdLandingCeiling = *thrust;
          }
          posholdTouchdownSpoolApplied = true;
        }
        posholdLandingCeiling -= POSHOLD_SPOOL_DOWN_RATE_PER_S * DT;
        if (posholdLandingCeiling < (float)this.thrustMin) {
          posholdLandingCeiling = (float)this.thrustMin;
        }
      } else {
        posholdTouchdownSpoolApplied = false;
      }
      if (*thrust > posholdLandingCeiling) {
        *thrust = posholdLandingCeiling;
      }
    } else if (setpoint->mode.z != modeDisable) {
      if (posholdLastAirborneThrust <= 0.0f) {
        posholdLastAirborneThrust = *thrust;
      } else {
        posholdLastAirborneThrust += 0.08f * (*thrust - posholdLastAirborneThrust);
      }
    }
    return;
  }

  if (verticalLandingProtection && !verticalLandingProtectionApplied) {
    /* Ground contact can make the vertical estimator report a short downward
     * velocity spike. Drop accumulated vertical corrections before they can
     * turn that spike into an upward thrust pulse. */
    pidReset(&this.pidZ.pid);
    pidReset(&this.pidZBaro.pid);
    pidReset(&this.pidVZ.pid);
    baroHeightHoldActive = false;
    verticalTakeoverBlendSteps = 0;
    verticalLandingProtectionApplied = true;
  } else if (!verticalLandingProtection) {
    verticalLandingProtectionApplied = false;
  }

  if (verticalResetRequested) {
    pidReset(&this.pidZ.pid);
    pidReset(&this.pidZBaro.pid);
    pidReset(&this.pidVZ.pid);
    baroHeightHoldActive = false;
    /* A bumpless transfer must preserve both collective thrust and vertical
     * motion. Otherwise a rising manual takeoff is abruptly commanded to
     * zero velocity on the first altitude-hold cycle. Limit the captured
     * estimate so a transient estimator spike cannot become a large command. */
    verticalTakeoverInitialVelocity = constrain(state->velocity.z, -0.30f, 0.50f);
    verticalTakeoverBlendSteps = VERTICAL_TAKEOVER_BLEND_STEPS;
    verticalResetRequested = false;
  }

  const bool barometerPrimary = positionEstimatorAltitudeBarometerIsPrimary();
  this.pidX.pid.outputLimit = xyVelMax * velMaxOverhead;
  this.pidY.pid.outputLimit = xyVelMax * velMaxOverhead;
  // The ROS landing detector will prematurely trip if
  // this value is below 0.5
  this.pidZ.pid.outputLimit = fmaxf(zVelMax, 0.5f)  * velMaxOverhead;

  float cosyaw = cosf(state->attitude.yaw * (float)M_PI / 180.0f);
  float sinyaw = sinf(state->attitude.yaw * (float)M_PI / 180.0f);
  float bodyvx = setpoint->velocity.x;
  float bodyvy = setpoint->velocity.y;

  // X, Y
  if (setpoint->mode.x == modeAbs) {
    setpoint->velocity.x = runPid(state->position.x, &this.pidX, setpoint->position.x, DT);
  } else if (setpoint->velocity_body) {
    setpoint->velocity.x = bodyvx * cosyaw - bodyvy * sinyaw;
  }
  if (setpoint->mode.y == modeAbs) {
    setpoint->velocity.y = runPid(state->position.y, &this.pidY, setpoint->position.y, DT);
  } else if (setpoint->velocity_body) {
    setpoint->velocity.y = bodyvy * cosyaw + bodyvx * sinyaw;
  }

  if (verticalTakeoverBlendSteps > 0U && setpoint->mode.z != modeDisable) {
    const float blend = 1.0f -
        (float)verticalTakeoverBlendSteps /
        (float)VERTICAL_TAKEOVER_BLEND_STEPS;
    setpoint->velocity.z =
        (1.0f - blend) * verticalTakeoverInitialVelocity +
        blend * setpoint->velocity.z;
  }

  if (setpoint->mode.z == modeAbs) {
    setpoint->velocity.z = runPid(state->position.z, &this.pidZ, setpoint->position.z, DT);
    baroHeightHoldActive = false;
  } else if (barometerPrimary && setpoint->mode.z == modeVelocity &&
             fabsf(setpoint->velocity.z) < 0.01f) {
    if (!baroHeightHoldActive) {
      baroHeightSetpoint = state->position.z;
      baroHeightHoldActive = true;
      pidReset(&this.pidZBaro.pid);
    }
    this.pidZBaro.pid.outputLimit = 0.5f;
    setpoint->velocity.z = runPid(state->position.z, &this.pidZBaro,
                                  baroHeightSetpoint, DT);
  } else {
    baroHeightHoldActive = false;
    pidReset(&this.pidZBaro.pid);
  }

  velocityController(thrust, attitude, setpoint, state);

  if (verticalTakeoverBlendSteps > 0U && setpoint->mode.z != modeDisable) {
    /* The velocity target is blended above. Let the reset velocity PID
     * generate hover/braking collective immediately instead of preserving an
     * unknown manual takeoff thrust. */
    verticalTakeoverBlendSteps--;
  } else if (setpoint->mode.z == modeDisable) {
    /* A stop or mode change during takeover must not leak the remaining
     * blend into a later POSHOLD or altitude-control activation. */
    verticalTakeoverBlendSteps = 0;
    verticalTakeoverInitialVelocity = 0.0f;
  }

  const uint16_t activeThrustBase = getActiveThrustBase();
  if (verticalDescentThrustLimit) {
    const uint32_t descentThrustLimit =
        (uint32_t)activeThrustBase + ALTHOLD_DESCENT_MAX_POSITIVE_COMPENSATION;
    if (*thrust > descentThrustLimit) {
      /* Preserve PID state and allow only a small braking correction while
       * full-low throttle expresses an explicit descent intent. */
      *thrust = descentThrustLimit;
    }
  }
  if (verticalLandingProtection) {
    uint16_t landingThrustCeiling = activeThrustBase;
    if (get_flight_mode() == ALTHOLD_MODE) {
      landingThrustCeiling = activeThrustBase > ALTHOLD_LANDING_THRUST_MARGIN ?
          activeThrustBase - ALTHOLD_LANDING_THRUST_MARGIN : 0U;
    }
    if (*thrust > landingThrustCeiling) {
      /* Once landing is latched, barometer height may jump far below zero due
       * to ground effect. Never let that error produce climb thrust. Pure
       * barometer ALTHOLD gets a ceiling below its nominal feed-forward value;
       * POS_HOLD retains its previous nominal-base ceiling. */
      *thrust = landingThrustCeiling;
    }
  }

}

void velocityController(float* thrust, attitude_t *attitude, setpoint_t *setpoint,
                                                             const state_t *state)
{
  this.pidVX.pid.outputLimit = rpLimit * rpLimitOverhead;
  this.pidVY.pid.outputLimit = rpLimit * rpLimitOverhead;
  // Set the output limit to the maximum thrust range
  this.pidVZ.pid.outputLimit = (UINT16_MAX / 2 / thrustScale);
  //this.pidVZ.pid.outputLimit = (this.thrustBase - this.thrustMin) / thrustScale;

  // Roll and Pitch
  float rollRaw  = runPid(state->velocity.x, &this.pidVX, setpoint->velocity.x, DT);
  float pitchRaw = runPid(state->velocity.y, &this.pidVY, setpoint->velocity.y, DT);

  float yawRad = state->attitude.yaw * (float)M_PI / 180;
  attitude->pitch = -(rollRaw  * cosf(yawRad)) - (pitchRaw * sinf(yawRad));
  attitude->roll  = -(pitchRaw * cosf(yawRad)) + (rollRaw  * sinf(yawRad));

  attitude->roll  = constrain(attitude->roll,  -rpLimit, rpLimit);
  attitude->pitch = constrain(attitude->pitch, -rpLimit, rpLimit);

  // Thrust
  /* In pure barometer ALTHOLD, a sustained descent command must not wind the
   * vertical-speed integrator far negative. Keep the integral correction that
   * was already needed for hover, but freeze it while commanding descent or
   * while the landing safety ceiling is active. P control remains active, so
   * descent response is preserved without leaving a delayed thrust deficit
   * when the pilot returns to hold or climb. Manual and POS_HOLD are excluded. */
  const bool freezeAltHoldDescentIntegral =
      get_flight_mode() == ALTHOLD_MODE &&
      (setpoint->velocity.z < 0.0f || verticalDescentThrustLimit ||
       verticalLandingProtection);
  const float savedVerticalIntegral = this.pidVZ.pid.integ;
  float thrustRaw = runPid(state->velocity.z, &this.pidVZ,
                           setpoint->velocity.z, DT);
  if (freezeAltHoldDescentIntegral) {
    this.pidVZ.pid.integ = savedVerticalIntegral;
    this.pidVZ.pid.outI = this.pidVZ.pid.ki * savedVerticalIntegral;
    thrustRaw = this.pidVZ.pid.outP + this.pidVZ.pid.outI +
                this.pidVZ.pid.outD;
    if (this.pidVZ.pid.outputLimit != 0.0f) {
      thrustRaw = constrain(thrustRaw, -this.pidVZ.pid.outputLimit,
                            this.pidVZ.pid.outputLimit);
    }
  }
  // Scale the thrust and add the common feed-forward term. In pure ALTHOLD,
  // a downward velocity request receives an additional 2600 counts so that
  // commanding a slower descent does not collapse collective thrust. Manual
  // mode bypasses this controller, and POS_HOLD does not receive this term.
  const uint32_t descentFeedForward =
      get_flight_mode() == ALTHOLD_MODE && setpoint->velocity.z < 0.0f ?
      ALTHOLD_DESCENT_FEED_FORWARD : 0U;
  const float commandedThrust = thrustRaw * thrustScale +
      (float)getActiveThrustBase() + (float)descentFeedForward;
  *thrust = commandedThrust > (float)UINT16_MAX ?
      UINT16_MAX : (uint16_t)commandedThrust;
  // Check for minimum thrust
  if (*thrust < this.thrustMin) {
    *thrust = this.thrustMin;
  }
}

void positionControllerResetPosXYPID(void)
{
  pidReset(&this.pidX.pid);
  pidReset(&this.pidY.pid);
}

void positionControllerResetXYPID(void)
{
  pidReset(&this.pidX.pid);
  pidReset(&this.pidY.pid);
  pidReset(&this.pidVX.pid);
  pidReset(&this.pidVY.pid);
  posholdVelDerivValid = false;
}

void positionControllerResetPosZPID(void)
{
  pidReset(&this.pidZ.pid);
}

void positionControllerResetZPID(void)
{
  pidReset(&this.pidZ.pid);
  pidReset(&this.pidVZ.pid);
  posholdLandingApplied = false;
  posholdTouchdownSpoolApplied = false;
  posholdLastAirborneThrust = 0.0f;
  posholdLandingCeiling = 0.0f;
  if (get_flight_mode() == POSHOLD_MODE) {
    posholdTakeoffRampSteps = POSHOLD_TAKEOFF_RAMP_STEPS;
  }
}

void positionControllerResetAllPID()
{
  pidReset(&this.pidX.pid);
  pidReset(&this.pidY.pid);
  pidReset(&this.pidZ.pid);
  pidReset(&this.pidZBaro.pid);
  pidReset(&this.pidVX.pid);
  pidReset(&this.pidVY.pid);
  pidReset(&this.pidVZ.pid);
  baroHeightHoldActive = false;
  verticalLandingProtectionApplied = false;
  verticalDescentThrustLimit = false;
  posholdVelDerivValid = false;
  posholdTakeoffRampSteps = 0U;
  posholdLandingActive = false;
  posholdTouchdownSpoolActive = false;
  posholdLandingApplied = false;
  posholdTouchdownSpoolApplied = false;
  posholdLastAirborneThrust = 0.0f;
  posholdLandingCeiling = 0.0f;
}

LOG_GROUP_START(posCtl)

LOG_ADD(LOG_FLOAT, targetVX, &this.pidVX.pid.desired)
LOG_ADD(LOG_FLOAT, targetVY, &this.pidVY.pid.desired)
LOG_ADD(LOG_FLOAT, targetVZ, &this.pidVZ.pid.desired)

LOG_ADD(LOG_FLOAT, targetX, &this.pidX.pid.desired)
LOG_ADD(LOG_FLOAT, targetY, &this.pidY.pid.desired)
LOG_ADD(LOG_FLOAT, targetZ, &this.pidZ.pid.desired)

LOG_ADD(LOG_FLOAT, Xp, &this.pidX.pid.outP)
LOG_ADD(LOG_FLOAT, Xi, &this.pidX.pid.outI)
LOG_ADD(LOG_FLOAT, Xd, &this.pidX.pid.outD)

LOG_ADD(LOG_FLOAT, Yp, &this.pidY.pid.outP)
LOG_ADD(LOG_FLOAT, Yi, &this.pidY.pid.outI)
LOG_ADD(LOG_FLOAT, Yd, &this.pidY.pid.outD)

LOG_ADD(LOG_FLOAT, Zp, &this.pidZ.pid.outP)
LOG_ADD(LOG_FLOAT, Zi, &this.pidZ.pid.outI)
LOG_ADD(LOG_FLOAT, Zd, &this.pidZ.pid.outD)

LOG_ADD(LOG_FLOAT, VXp, &this.pidVX.pid.outP)
LOG_ADD(LOG_FLOAT, VXi, &this.pidVX.pid.outI)
LOG_ADD(LOG_FLOAT, VXd, &this.pidVX.pid.outD)

LOG_ADD(LOG_FLOAT, VZp, &this.pidVZ.pid.outP)
LOG_ADD(LOG_FLOAT, VZi, &this.pidVZ.pid.outI)
LOG_ADD(LOG_FLOAT, VZd, &this.pidVZ.pid.outD)

LOG_GROUP_STOP(posCtl)

PARAM_GROUP_START(velCtlPid)

PARAM_ADD(PARAM_FLOAT, vxKp, &this.pidVX.pid.kp)
PARAM_ADD(PARAM_FLOAT, vxKi, &this.pidVX.pid.ki)
PARAM_ADD(PARAM_FLOAT, vxKd, &this.pidVX.pid.kd)

PARAM_ADD(PARAM_FLOAT, vyKp, &this.pidVY.pid.kp)
PARAM_ADD(PARAM_FLOAT, vyKi, &this.pidVY.pid.ki)
PARAM_ADD(PARAM_FLOAT, vyKd, &this.pidVY.pid.kd)

PARAM_ADD(PARAM_FLOAT, vzKp, &this.pidVZ.pid.kp)
PARAM_ADD(PARAM_FLOAT, vzKi, &this.pidVZ.pid.ki)
PARAM_ADD(PARAM_FLOAT, vzKd, &this.pidVZ.pid.kd)

PARAM_GROUP_STOP(velCtlPid)

PARAM_GROUP_START(posCtlPid)

PARAM_ADD(PARAM_FLOAT, xKp, &this.pidX.pid.kp)
PARAM_ADD(PARAM_FLOAT, xKi, &this.pidX.pid.ki)
PARAM_ADD(PARAM_FLOAT, xKd, &this.pidX.pid.kd)

PARAM_ADD(PARAM_FLOAT, yKp, &this.pidY.pid.kp)
PARAM_ADD(PARAM_FLOAT, yKi, &this.pidY.pid.ki)
PARAM_ADD(PARAM_FLOAT, yKd, &this.pidY.pid.kd)

PARAM_ADD(PARAM_FLOAT, zKp, &this.pidZ.pid.kp)
PARAM_ADD(PARAM_FLOAT, zKi, &this.pidZ.pid.ki)
PARAM_ADD(PARAM_FLOAT, zKd, &this.pidZ.pid.kd)
PARAM_ADD(PARAM_FLOAT, baroZKp, &this.pidZBaro.pid.kp)
PARAM_ADD(PARAM_FLOAT, baroZKi, &this.pidZBaro.pid.ki)
PARAM_ADD(PARAM_FLOAT, baroZKd, &this.pidZBaro.pid.kd)

PARAM_ADD(PARAM_UINT16, thrustBase, &this.thrustBase)
PARAM_ADD(PARAM_UINT16, thrustMin, &this.thrustMin)

PARAM_ADD(PARAM_FLOAT, rpLimit,  &rpLimit)
PARAM_ADD(PARAM_FLOAT, xyVelMax, &xyVelMax)
PARAM_ADD(PARAM_FLOAT, zVelMax,  &zVelMax)

PARAM_GROUP_STOP(posCtlPid)
