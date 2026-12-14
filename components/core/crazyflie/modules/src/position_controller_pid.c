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
#include "FreeRTOS.h"
#include "task.h"
#include "position_controller.h"
#include "position_estimator.h"
#include "estimator_kalman.h"
#include "crtp_commander.h"
#include "poshold_state.h"
#include "pm_esplane.h"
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
static lpf2pData posholdVelFilterX;
static lpf2pData posholdVelFilterY;
static bool posholdVelFilterInited = false;
static bool posholdVelFilterValid = false;
static lpf2pData posholdVelDerivFilterX;
static lpf2pData posholdVelDerivFilterY;
static bool posholdVelDerivFilterInited = false;
static bool posholdVelDerivValid = false;
static float posholdPrevBodyVx = 0.0f;
static float posholdPrevBodyVy = 0.0f;
static uint16_t posholdTakeoffRampSteps = 0U;
static bool posholdTakeoffProbeActive = false;
static uint16_t posholdTakeoffProbeTicks = 0U;
static float posholdTakeoffProbeThrust = 18000.0f;
static float posholdProbeGndRollDeg = 0.0f;
static float posholdProbeGndPitchDeg = 0.0f;
static volatile bool posholdLandingActive = false;
static volatile bool posholdTouchdownSpoolActive = false;
static bool posholdLandingApplied = false;
static bool posholdTouchdownSpoolApplied = false;
static float posholdLastAirborneThrust = 0.0f;
#define POSHOLD_DEFAULT_HOVER_NORM 35600.0f
#define ALTHOLD_BARO_DEFAULT_HOVER_NORM 36600.0f
static float posholdHoverThrustNorm = POSHOLD_DEFAULT_HOVER_NORM;
static float altholdHoverThrustNorm = ALTHOLD_BARO_DEFAULT_HOVER_NORM;
static float altholdLandingBaseNorm = ALTHOLD_BARO_DEFAULT_HOVER_NORM;
static uint16_t altholdLandingSteps = 0U;
static bool altholdFloorStallLatched = false;
static float posholdLearnedHoverThrust = 0.0f;
static float posholdVbatFilt = 3.65f;
static bool posholdVbatFiltInited = false;
static bool posholdPrevXYClosedLoop = false;
static lpf2pData posholdDobAttLpfP;
static lpf2pData posholdDobAttLpfR;
static float posholdDobPitchLag = 0.0f;
static float posholdDobRollLag = 0.0f;
static float posholdDobVxFilt = 0.0f;
static float posholdDobVyFilt = 0.0f;
static float posholdDobPitchFilt = 0.0f;
static float posholdDobRollFilt = 0.0f;
static bool posholdDobFilterValid = false;
static float posholdTrimPitchDeg = 0.0f;
static float posholdTrimRollDeg = 0.0f;
static float posholdPlumbVxFilt = 0.0f;
static float posholdPlumbVyFilt = 0.0f;
static float posholdPlumbPitchFilt = 0.0f;
static float posholdPlumbRollFilt = 0.0f;
static float posholdPlumbTrimPitchDeg = 0.0f;
static float posholdPlumbTrimRollDeg = 0.0f;
static float posholdLandingCeiling = 0.0f;
static bool posholdGainsActive = false;

#define POSHOLD_VEL_LPF_HZ       11.0f
#define POSHOLD_VEL_DERIV_LPF_HZ 5.0f
#define POSHOLD_VEL_MEAS_KD      1.02f
#define POSHOLD_RP_LIMIT_DEG     12.0f
#define POSHOLD_TAKEOFF_RAMP_STEPS 16U
#define POSHOLD_SPOOL_DOWN_RATE_PER_S    50000.0f
#define POSHOLD_LANDING_MAX_MARGIN       2200.0f
#define POSHOLD_LANDING_VZ_KP            19.5f
#define POSHOLD_LANDING_VZ_KI_SCALE      0.45f
#define POSHOLD_TAKEOFF_VZ_KP            21.0f
#define POSHOLD_TAKEOFF_VZ_KI            14.0f
#define POSHOLD_PROBE_START_THRUST       18000.0f
#define POSHOLD_PROBE_MAX_THRUST         54000.0f
#define POSHOLD_VBAT_NOMINAL_V           3.65f
#define POSHOLD_VBAT_THRUST_EXP          1.75f
#define POSHOLD_DOB_MATCH_TAU_S          0.110f
#define POSHOLD_DOB_TAU_HOLD_S           0.85f
#define POSHOLD_DOB_TAU_MOVE_S           1.80f
#define POSHOLD_DOB_TAU_TAKEOFF_S        0.42f
#define POSHOLD_DOB_TRIM_MAX_DEG         3.5f
#define POSHOLD_PLUMB_MATCH_TAU_S        0.065f
#define POSHOLD_PLUMB_TAU_S              0.14f
#define POSHOLD_PLUMB_TRIM_MAX_DEG       2.8f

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

float posholdControllerGetVbatScale(void)
{
  const float vbat = pmGetBatteryVoltage();
  if (isfinite(vbat) && vbat >= 2.70f && vbat <= 4.40f) {
    if (!posholdVbatFiltInited) {
      posholdVbatFilt = vbat;
      posholdVbatFiltInited = true;
    } else {
      posholdVbatFilt += 0.05f * (vbat - posholdVbatFilt);
    }
  }
  /* Brushed-715 motor-prop aerodynamic hover power law: T_hover(Vbat) = T_norm * (3.65V / Vbat)^1.75,
   * unifying vertical collective and rotational torque loop gain from 4.2V full charge down to 3.0V. */
  const float ratio = POSHOLD_VBAT_NOMINAL_V / fmaxf(posholdVbatFilt, 2.70f);
  return constrain(powf(ratio, POSHOLD_VBAT_THRUST_EXP), 0.76f, 1.42f);
}

static float posholdEstimateHoverThrustSeed(void)
{
  /* Continuous physics-based voltage normalization:
   * T_hover(Vbat) = activeHoverNorm * (3.65V / Vbat_filt)^1.75, keeping
   * POSHOLD_MODE and ALTHOLD_MODE hover baselines strictly decoupled. */
  const float vScale = posholdControllerGetVbatScale();
  const float activeNorm = (get_flight_mode() == ALTHOLD_MODE)
                               ? altholdHoverThrustNorm
                               : posholdHoverThrustNorm;
  const float est = constrain(activeNorm * vScale, 28500.0f, 55500.0f);
  posholdLearnedHoverThrust = est;
  return est;
}

void altholdControllerSetHoverNorm(float hoverNorm)
{
  if (isfinite(hoverNorm) && hoverNorm >= 28000.0f && hoverNorm <= 49000.0f) {
    altholdHoverThrustNorm = hoverNorm;
  }
}

float altholdControllerGetHoverNorm(void)
{
  return altholdHoverThrustNorm;
}

float posholdControllerGetHoverThrustEstimate(void)
{
  return posholdEstimateHoverThrustSeed();
}

float posholdControllerGetLearnedHoverNorm(void)
{
  return posholdHoverThrustNorm;
}

void posholdControllerSetLearnedHoverNorm(float hoverNorm)
{
  if (isfinite(hoverNorm) && hoverNorm >= 28000.0f && hoverNorm <= 49000.0f) {
    posholdHoverThrustNorm = hoverNorm;
  }
}

void posholdControllerGetHoverTiltTrim(float *rollTrimDeg, float *pitchTrimDeg)
{
  if (rollTrimDeg) *rollTrimDeg = posholdTrimRollDeg;
  if (pitchTrimDeg) *pitchTrimDeg = posholdTrimPitchDeg;
}

void posholdControllerSetHoverTiltTrim(float rollTrimDeg, float pitchTrimDeg)
{
  if (isfinite(rollTrimDeg) && isfinite(pitchTrimDeg)) {
    posholdTrimRollDeg = constrain(rollTrimDeg, -POSHOLD_DOB_TRIM_MAX_DEG, POSHOLD_DOB_TRIM_MAX_DEG);
    posholdTrimPitchDeg = constrain(pitchTrimDeg, -POSHOLD_DOB_TRIM_MAX_DEG, POSHOLD_DOB_TRIM_MAX_DEG);
  }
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
    posholdGainsActive = true;
    if (posholdLandingActive && !posholdLandingApplied) {
      /* Preserve pidVZ integral on HOVER -> LANDING so battery-compensated
       * hover thrust (~44000 at 3.38V) supports a gentle controlled flare
       * instead of dropping abruptly to thrustBase (40000). */
      pidReset(&this.pidZ.pid);
      const float baseHover = (posholdLastAirborneThrust >= 28000.0f)
                                  ? posholdLastAirborneThrust
                                  : posholdEstimateHoverThrustSeed();
      posholdLandingCeiling = constrain(baseHover + POSHOLD_LANDING_MAX_MARGIN,
                                        29000.0f, 60000.0f);
      posholdPlumbTrimPitchDeg = 0.0f;
      posholdPlumbTrimRollDeg = 0.0f;
      posholdLandingApplied = true;
      posholdTouchdownSpoolApplied = false;
    } else if (!posholdLandingActive) {
      posholdLandingApplied = false;
      posholdTouchdownSpoolApplied = false;
    }

    /* Tuned for Tiny-Drone camera airframe:
     * - Outer pos: kp=1.15, ki=0.0 (damps 0.25-0.30 Hz 4-second hover oscillation)
     * - Inner vel: 14 Hz LPF + kp=14.0, ki=0.75 (iLimit=4.0 deg, frozen during stick velocity)
     *   + 6 Hz derivative-on-measurement kd=0.95 */
    if (!posholdVelFilterInited) {
      lpf2pInit(&posholdVelFilterX, POSITION_RATE, POSHOLD_VEL_LPF_HZ);
      lpf2pInit(&posholdVelFilterY, POSITION_RATE, POSHOLD_VEL_LPF_HZ);
      posholdVelFilterInited = true;
    }
    if (!posholdVelDerivFilterInited) {
      lpf2pInit(&posholdVelDerivFilterX, POSITION_RATE, POSHOLD_VEL_DERIV_LPF_HZ);
      lpf2pInit(&posholdVelDerivFilterY, POSITION_RATE, POSHOLD_VEL_DERIV_LPF_HZ);
      posholdVelDerivFilterInited = true;
    }
    const poshold_phase_t phPhaseNow = posholdRuntimeGetPhase();
    if (phPhaseNow == POSHOLD_PHASE_ESTOP) {
      posholdTrimPitchDeg = 0.0f;
      posholdTrimRollDeg = 0.0f;
      posholdPlumbTrimPitchDeg = 0.0f;
      posholdPlumbTrimRollDeg = 0.0f;
      posholdDobFilterValid = false;
    } else if (phPhaseNow == POSHOLD_PHASE_GROUND || phPhaseNow == POSHOLD_PHASE_SPINUP) {
      posholdPlumbTrimPitchDeg = 0.0f;
      posholdPlumbTrimRollDeg = 0.0f;
    } else if (phPhaseNow == POSHOLD_PHASE_HOVER) {
      const float plumbDecay = 0.40f / (0.40f + DT);
      posholdPlumbTrimPitchDeg *= plumbDecay;
      posholdPlumbTrimRollDeg *= plumbDecay;
      if (fabsf(posholdPlumbTrimPitchDeg) < 1e-4f) posholdPlumbTrimPitchDeg = 0.0f;
      if (fabsf(posholdPlumbTrimRollDeg) < 1e-4f) posholdPlumbTrimRollDeg = 0.0f;
    }
    float plumbGainWeight = 0.0f;
    float plumbDobWeight = 0.0f;
    if (phPhaseNow == POSHOLD_PHASE_TAKEOFF) {
      plumbGainWeight = 1.0f - constrain((state->position.z - 0.32f) / 0.16f, 0.0f, 1.0f);
      plumbDobWeight = 1.0f;
    } else if (posholdLandingActive || phPhaseNow == POSHOLD_PHASE_LANDING) {
      plumbGainWeight = 1.0f - constrain((state->position.z - 0.24f) / 0.16f, 0.0f, 1.0f);
      plumbDobWeight = plumbGainWeight;
    } else if (phPhaseNow == POSHOLD_PHASE_HOVER) {
      plumbDobWeight = 1.0f;
    }
    /* Unified horizontal position/velocity gains across TAKEOFF, HOVER, and LANDING
     * with strict single-scale separation (delay-matched DOB tau=0.85s + fine ki=0.35),
     * augmented ONLY in near-ground TAKEOFF/LANDING by altitude-scheduled Plumb-Line stiffness. */
    this.pidX.pid.kp = 1.35f;
    this.pidX.pid.ki = 0.0f;
    this.pidY.pid.kp = 1.35f;
    this.pidY.pid.ki = 0.0f;
    this.pidVX.pid.kp = 16.2f;
    this.pidVX.pid.ki = 0.35f;
    this.pidVX.pid.kd = 0.0f;
    this.pidVX.pid.iLimit = 1.4f;
    this.pidVY.pid.kp = 16.2f;
    this.pidVY.pid.ki = 0.35f;
    this.pidVY.pid.kd = 0.0f;
    this.pidVY.pid.iLimit = 1.4f;
    if (plumbGainWeight > 0.0f) {
      this.pidX.pid.kp += 0.65f * plumbGainWeight;
      this.pidY.pid.kp += 0.65f * plumbGainWeight;
      this.pidVX.pid.kp += 8.8f * plumbGainWeight;
      this.pidVY.pid.kp += 8.8f * plumbGainWeight;
    }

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
    const float ff_body_vx = setpoint->velocity_body
                                 ? setpoint->velocity.x
                                 : (globalvx * cosyaw + globalvy * sinyaw);
    const float ff_body_vy = setpoint->velocity_body
                                 ? setpoint->velocity.y
                                 : (globalvy * cosyaw - globalvx * sinyaw);

    Axis3f setpoint_velocity;
    setpoint_velocity.x = setpoint->velocity.x;
    setpoint_velocity.y = setpoint->velocity.y;
    setpoint_velocity.z = setpoint->velocity.z;

    if (setpoint->mode.x == modeAbs) {
      setpoint_velocity.x = constrain(
          runPid(state_body_x, &this.pidX, setp_body_x, DT) + ff_body_vx,
          -this.pidX.pid.outputLimit, this.pidX.pid.outputLimit);
    } else if (!setpoint->velocity_body) {
      setpoint_velocity.x = globalvx * cosyaw + globalvy * sinyaw;
    }
    if (setpoint->mode.y == modeAbs) {
      setpoint_velocity.y = constrain(
          runPid(state_body_y, &this.pidY, setp_body_y, DT) + ff_body_vy,
          -this.pidY.pid.outputLimit, this.pidY.pid.outputLimit);
    } else if (!setpoint->velocity_body) {
      setpoint_velocity.y = globalvy * cosyaw - globalvx * sinyaw;
    }
    if (setpoint->mode.z == modeAbs) {
      /* Proportional outer Z tracking + continuous trajectory velocity feedforward:
       * eliminates mid-climb mode switches and double-integrator altitude rebound. */
      this.pidZ.pid.integ = 0.0f;
      float zPosCorr = this.pidZ.pid.kp * (setpoint->position.z - state->position.z);
      if (phPhaseNow == POSHOLD_PHASE_TAKEOFF && zPosCorr < -0.09f) {
        zPosCorr = -0.09f;
      }
      setpoint_velocity.z = constrain(
          zPosCorr + setpoint->velocity.z,
          -this.pidZ.pid.outputLimit, this.pidZ.pid.outputLimit);
    }

    this.pidVX.pid.outputLimit = POSHOLD_RP_LIMIT_DEG * rpLimitOverhead;
    this.pidVY.pid.outputLimit = POSHOLD_RP_LIMIT_DEG * rpLimitOverhead;
    this.pidVZ.pid.outputLimit = (UINT16_MAX / 2 / thrustScale);

    const bool xyClosedLoopNow =
        (setpoint->mode.x != modeDisable && setpoint->mode.y != modeDisable);
    if (xyClosedLoopNow && !posholdPrevXYClosedLoop) {
      posholdVelFilterValid = false;
      posholdVelDerivValid = false;
    }
    posholdPrevXYClosedLoop = xyClosedLoopNow;

    float raw_body_vx = state->velocity.x * cosyaw + state->velocity.y * sinyaw;
    float raw_body_vy = -state->velocity.x * sinyaw + state->velocity.y * cosyaw;
    float state_body_vx = raw_body_vx;
    float state_body_vy = raw_body_vy;
    if (isfinite(raw_body_vx) && isfinite(raw_body_vy)) {
      if (!posholdVelFilterValid) {
        lpf2pInit(&posholdVelFilterX, POSITION_RATE, POSHOLD_VEL_LPF_HZ);
        lpf2pInit(&posholdVelFilterY, POSITION_RATE, POSHOLD_VEL_LPF_HZ);
        for (int i = 0; i < 8; i++) {
          state_body_vx = lpf2pApply(&posholdVelFilterX, raw_body_vx);
          state_body_vy = lpf2pApply(&posholdVelFilterY, raw_body_vy);
        }
        posholdVelFilterInited = true;
        posholdVelFilterValid = true;
      } else {
        state_body_vx = lpf2pApply(&posholdVelFilterX, raw_body_vx);
        state_body_vy = lpf2pApply(&posholdVelFilterY, raw_body_vy);
      }
    }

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

    /* Delay-matched & flow-gated Model-Residual Disturbance Observer (DOB):
     * passes attitude through the exact same 11 Hz 2-pole filter + 30ms EKF optical-flow lag
     * as state_body_vx so 0.78 Hz outer maneuvers cancel with 0 ms phase mismatch, and freezes
     * updates across optical-flow gaps (>20ms) so skips never kick equilibrium hover trim. */
    if (setpoint->mode.z != modeDisable && !posholdTouchdownSpoolActive &&
        state->position.z >= 0.026f &&
        isfinite(state->attitude.pitch) && isfinite(state->attitude.roll) &&
        fabsf(state->attitude.pitch) < 9.5f && fabsf(state->attitude.roll) < 9.5f) {
      const float dobAlpha = DT / (POSHOLD_DOB_MATCH_TAU_S + DT);
      const float plumbAlpha = DT / (POSHOLD_PLUMB_MATCH_TAU_S + DT);
      const float flowLagAlpha = DT / (0.030f + DT);
      if (!posholdDobFilterValid) {
        lpf2pInit(&posholdDobAttLpfP, POSITION_RATE, POSHOLD_VEL_LPF_HZ);
        lpf2pInit(&posholdDobAttLpfR, POSITION_RATE, POSHOLD_VEL_LPF_HZ);
        float pLpf = state->attitude.pitch;
        float rLpf = state->attitude.roll;
        for (int i = 0; i < 8; i++) {
          pLpf = lpf2pApply(&posholdDobAttLpfP, state->attitude.pitch);
          rLpf = lpf2pApply(&posholdDobAttLpfR, state->attitude.roll);
        }
        posholdDobPitchLag = pLpf;
        posholdDobRollLag = rLpf;
        posholdDobVxFilt = state_body_vx;
        posholdDobVyFilt = state_body_vy;
        posholdDobPitchFilt = pLpf;
        posholdDobRollFilt = rLpf;
        posholdPlumbVxFilt = state_body_vx;
        posholdPlumbVyFilt = state_body_vy;
        posholdPlumbPitchFilt = pLpf;
        posholdPlumbRollFilt = rLpf;
        posholdDobFilterValid = true;
      } else {
        const float pLpf = lpf2pApply(&posholdDobAttLpfP, state->attitude.pitch);
        const float rLpf = lpf2pApply(&posholdDobAttLpfR, state->attitude.roll);
        posholdDobPitchLag += flowLagAlpha * (pLpf - posholdDobPitchLag);
        posholdDobRollLag += flowLagAlpha * (rLpf - posholdDobRollLag);
        const float prevDobVx = posholdDobVxFilt;
        const float prevDobVy = posholdDobVyFilt;
        posholdDobVxFilt += dobAlpha * (state_body_vx - posholdDobVxFilt);
        posholdDobVyFilt += dobAlpha * (state_body_vy - posholdDobVyFilt);
        posholdDobPitchFilt += dobAlpha * (posholdDobPitchLag - posholdDobPitchFilt);
        posholdDobRollFilt += dobAlpha * (posholdDobRollLag - posholdDobRollFilt);
        const float rawDvxDob = (posholdDobVxFilt - prevDobVx) / DT;
        const float rawDvyDob = (posholdDobVyFilt - prevDobVy) / DT;

        const float prevPlumbVx = posholdPlumbVxFilt;
        const float prevPlumbVy = posholdPlumbVyFilt;
        posholdPlumbVxFilt += plumbAlpha * (state_body_vx - posholdPlumbVxFilt);
        posholdPlumbVyFilt += plumbAlpha * (state_body_vy - posholdPlumbVyFilt);
        posholdPlumbPitchFilt += plumbAlpha * (posholdDobPitchLag - posholdPlumbPitchFilt);
        posholdPlumbRollFilt += plumbAlpha * (posholdDobRollLag - posholdPlumbRollFilt);
        const float rawDvxPlumb = (posholdPlumbVxFilt - prevPlumbVx) / DT;
        const float rawDvyPlumb = (posholdPlumbVyFilt - prevPlumbVy) / DT;

        const uint32_t lastFlowTick = estimatorKalmanGetLastFlowTick();
        const bool flowFreshForDob =
            (lastFlowTick != 0U) &&
            ((uint32_t)(xTaskGetTickCount() - lastFlowTick) <= (uint32_t)pdMS_TO_TICKS(20));
        const float gDeg = 0.171217f; /* 9.81 * pi / 180 */
        const bool stickMoving = (posholdRuntimeIsXYMovingOrBraking() ||
                                  fabsf(ff_body_vx) > 0.02f || fabsf(ff_body_vy) > 0.02f ||
                                  setpoint->mode.x != modeAbs || setpoint->mode.y != modeAbs);
        const bool allowPermDob =
            (phPhaseNow == POSHOLD_PHASE_HOVER && state->position.z >= 0.18f) ||
            (phPhaseNow == POSHOLD_PHASE_TAKEOFF && state->position.z >= 0.22f &&
             fabsf(state->velocity.z) <= 0.28f && !stickMoving) ||
            ((posholdLandingActive || phPhaseNow == POSHOLD_PHASE_LANDING) &&
             state->position.z >= 0.24f && fabsf(state->velocity.z) <= 0.20f && !stickMoving);
        if (flowFreshForDob && allowPermDob &&
            fabsf(rawDvxDob) <= 1.8f && fabsf(rawDvyDob) <= 1.8f) {
          const float instPitchEq = constrain(
              posholdDobPitchFilt + (rawDvxDob + 0.12f * posholdDobVxFilt) / gDeg,
              -POSHOLD_DOB_TRIM_MAX_DEG, POSHOLD_DOB_TRIM_MAX_DEG);
          const float instRollEq = constrain(
              posholdDobRollFilt + (rawDvyDob + 0.12f * posholdDobVyFilt) / gDeg,
              -POSHOLD_DOB_TRIM_MAX_DEG, POSHOLD_DOB_TRIM_MAX_DEG);
          const float tauDob =
              (phPhaseNow == POSHOLD_PHASE_TAKEOFF && !stickMoving)
                  ? POSHOLD_DOB_TAU_TAKEOFF_S
                  : (stickMoving ? POSHOLD_DOB_TAU_MOVE_S : POSHOLD_DOB_TAU_HOLD_S);
          const float trimStep = DT / (tauDob + DT);
          posholdTrimPitchDeg = constrain(
              posholdTrimPitchDeg + trimStep * (instPitchEq - posholdTrimPitchDeg),
              -POSHOLD_DOB_TRIM_MAX_DEG, POSHOLD_DOB_TRIM_MAX_DEG);
          posholdTrimRollDeg = constrain(
              posholdTrimRollDeg + trimStep * (instRollEq - posholdTrimRollDeg),
              -POSHOLD_DOB_TRIM_MAX_DEG, POSHOLD_DOB_TRIM_MAX_DEG);
        }

        const bool allowPlumbDob =
            (phPhaseNow == POSHOLD_PHASE_TAKEOFF && state->position.z <= 0.50f) ||
            ((posholdLandingActive || phPhaseNow == POSHOLD_PHASE_LANDING) &&
             state->position.z >= 0.042f && state->position.z <= 0.36f);
        if (flowFreshForDob && allowPlumbDob && !stickMoving &&
            fabsf(rawDvxPlumb) <= 2.6f && fabsf(rawDvyPlumb) <= 2.6f) {
          const float plumbPitchEq = constrain(
              posholdPlumbPitchFilt + (rawDvxPlumb + 0.12f * posholdPlumbVxFilt) / gDeg,
              -POSHOLD_DOB_TRIM_MAX_DEG, POSHOLD_DOB_TRIM_MAX_DEG);
          const float plumbRollEq = constrain(
              posholdPlumbRollFilt + (rawDvyPlumb + 0.12f * posholdPlumbVyFilt) / gDeg,
              -POSHOLD_DOB_TRIM_MAX_DEG, POSHOLD_DOB_TRIM_MAX_DEG);
          const float resPitch = constrain(plumbPitchEq - posholdTrimPitchDeg,
                                           -POSHOLD_PLUMB_TRIM_MAX_DEG, POSHOLD_PLUMB_TRIM_MAX_DEG);
          const float resRoll = constrain(plumbRollEq - posholdTrimRollDeg,
                                          -POSHOLD_PLUMB_TRIM_MAX_DEG, POSHOLD_PLUMB_TRIM_MAX_DEG);
          const float plumbStep = DT / (POSHOLD_PLUMB_TAU_S + DT);
          posholdPlumbTrimPitchDeg = constrain(
              posholdPlumbTrimPitchDeg + plumbStep * (resPitch - posholdPlumbTrimPitchDeg),
              -POSHOLD_PLUMB_TRIM_MAX_DEG, POSHOLD_PLUMB_TRIM_MAX_DEG);
          posholdPlumbTrimRollDeg = constrain(
              posholdPlumbTrimRollDeg + plumbStep * (resRoll - posholdPlumbTrimRollDeg),
              -POSHOLD_PLUMB_TRIM_MAX_DEG, POSHOLD_PLUMB_TRIM_MAX_DEG);
        }
      }
    } else if (setpoint->mode.z == modeDisable) {
      posholdDobFilterValid = false;
      posholdPlumbTrimPitchDeg = 0.0f;
      posholdPlumbTrimRollDeg = 0.0f;
    }

    const float savedIntegVX = this.pidVX.pid.integ;
    const float savedIntegVY = this.pidVY.pid.integ;
    const float velMeasKd = POSHOLD_VEL_MEAS_KD + 0.32f * plumbGainWeight;
    float vxFeedback = runPid(state_body_vx, &this.pidVX, setpoint_velocity.x, DT) -
                       velMeasKd * dvxFilt;
    float vyFeedback = runPid(state_body_vy, &this.pidVY, setpoint_velocity.y, DT) -
                       velMeasKd * dvyFilt;
    const bool nearGroundTransFreeze =
        (phPhaseNow == POSHOLD_PHASE_TAKEOFF && state->position.z < 0.22f) ||
        ((posholdLandingActive || phPhaseNow == POSHOLD_PHASE_LANDING) && state->position.z < 0.24f);
    /* Freeze fine residual integrator during active stick velocity / braking / near-ground fountain;
     * persistent DOB trim (posholdTrimPitchDeg/RollDeg) already provides maneuver-invariant trim. */
    if (nearGroundTransFreeze || setpoint->mode.x != modeAbs || posholdRuntimeIsXYMovingOrBraking() || fabsf(ff_body_vx) > 0.02f) {
      this.pidVX.pid.integ = savedIntegVX;
    }
    if (nearGroundTransFreeze || setpoint->mode.y != modeAbs || posholdRuntimeIsXYMovingOrBraking() || fabsf(ff_body_vy) > 0.02f) {
      this.pidVY.pid.integ = savedIntegVY;
    }

    float rpLimitNow = POSHOLD_RP_LIMIT_DEG;
    float zScale = 1.0f;
    if (posholdLandingActive && state->position.z < 0.070f) {
      /* Keep 100% lateral braking all the way down through the IGE fountain to 4.2cm,
       * blend smoothly 4.2cm -> 2.4cm, and lock to pure learned hover level trim
       * (DOB + fine integral, zScale=0) only at <=2.4cm or touchdown spool-down. */
      if (posholdTouchdownSpoolActive || state->position.z <= 0.024f) {
        zScale = 0.0f;
      } else if (state->position.z < 0.042f) {
        zScale = constrain((state->position.z - 0.024f) / 0.018f, 0.0f, 1.0f);
      }
      rpLimitNow = 6.5f;
    } else if (posholdRuntimeIsTakeoffActive() && state->position.z < 0.08f) {
      zScale = constrain(0.82f + 0.18f * (state->position.z / 0.08f), 0.82f, 1.0f);
      rpLimitNow = 8.5f;
    }

    const float vxFineTrim = this.pidVX.pid.integ * this.pidVX.pid.ki;
    const float vyFineTrim = this.pidVY.pid.integ * this.pidVY.pid.ki;
    const float vxDynamic = (vxFeedback - vxFineTrim - plumbDobWeight * posholdPlumbTrimPitchDeg) * zScale;
    const float vyDynamic = (vyFeedback - vyFineTrim - plumbDobWeight * posholdPlumbTrimRollDeg) * zScale;

    attitude->pitch = posholdTrimPitchDeg - (vxFineTrim + vxDynamic);
    attitude->roll  = posholdTrimRollDeg  - (vyFineTrim + vyDynamic);

    attitude->roll  = constrain(attitude->roll,  -rpLimitNow, rpLimitNow);
    attitude->pitch = constrain(attitude->pitch, -rpLimitNow, rpLimitNow);

    const float vScale = posholdControllerGetVbatScale();
    float hoverThrustCenter = posholdEstimateHoverThrustSeed();

    /* Decisive ~0.24s smooth liftoff unweighting ramp (zero floor-sit throttling):
     * traverses the half-unweighted skid-contact zone cleanly from 0.74*H through breakaway at
     * 1.30*H/s so rigid skids never sit chattering on the floor, then hands off bumplessly to pidVZ. */
    if (posholdRuntimeIsTakeoffActive() && !posholdLandingActive &&
        !posholdRuntimeIsTakeoffUnweighted()) {
      if (!posholdTakeoffProbeActive) {
        posholdTakeoffProbeActive = true;
        posholdTakeoffProbeTicks = 0U;
        posholdTakeoffProbeThrust =
            constrain(0.72f * hoverThrustCenter, POSHOLD_PROBE_START_THRUST, 44000.0f);
        posholdProbeGndRollDeg = isfinite(state->attitude.roll)
                                     ? constrain(state->attitude.roll, -1.5f, 1.5f)
                                     : 0.0f;
        posholdProbeGndPitchDeg = isfinite(state->attitude.pitch)
                                      ? constrain(state->attitude.pitch, -1.5f, 1.5f)
                                      : 0.0f;
      }
      posholdTakeoffProbeTicks++;
      const float probeCeil =
          constrain(1.00f * hoverThrustCenter, 30500.0f, POSHOLD_PROBE_MAX_THRUST);
      const float probeRate = 0.85f * hoverThrustCenter;
      posholdTakeoffProbeThrust = constrain(
          posholdTakeoffProbeThrust + probeRate * DT,
          POSHOLD_PROBE_START_THRUST, probeCeil);
      this.pidVZ.pid.integ = 0.0f;
      *thrust = posholdTakeoffProbeThrust;
      posholdLastAirborneThrust = posholdTakeoffProbeThrust;
      return;
    }

    if (posholdTakeoffProbeActive && !posholdLandingActive) {
      this.pidVZ.pid.integ = 0.0f;
      posholdTakeoffRampSteps = 0U;
      posholdTakeoffProbeActive = false;
      posholdTakeoffProbeTicks = 0U;
    }

    float thrustRaw = 0.0f;
    if (posholdLandingActive) {
      this.pidVZ.pid.kp = this.pidVZ.init.kp;
      this.pidVZ.pid.ki = POSHOLD_TAKEOFF_VZ_KI;
      if (state->position.z <= 0.095f &&
          state->velocity.z > -0.095f && !posholdTouchdownSpoolActive) {
        this.pidVZ.pid.integ = constrain(this.pidVZ.pid.integ - 0.55f * DT,
                                         -this.pidVZ.pid.iLimit,
                                         this.pidVZ.pid.iLimit);
      }
      const float savedVzInteg = this.pidVZ.pid.integ;
      (void)runPid(state->velocity.z, &this.pidVZ, setpoint_velocity.z, DT);
      float integDelta = POSHOLD_LANDING_VZ_KI_SCALE * (this.pidVZ.pid.integ - savedVzInteg);
      this.pidVZ.pid.integ = constrain(savedVzInteg + integDelta,
                                       -this.pidVZ.pid.iLimit,
                                       this.pidVZ.pid.iLimit);
      this.pidVZ.pid.outP = POSHOLD_LANDING_VZ_KP * this.pidVZ.pid.error;
      this.pidVZ.pid.outI = this.pidVZ.pid.ki * this.pidVZ.pid.integ;
      thrustRaw = constrain(this.pidVZ.pid.outP + this.pidVZ.pid.outI,
                            -this.pidVZ.pid.outputLimit,
                            this.pidVZ.pid.outputLimit);
    } else {
      this.pidVZ.pid.kp = POSHOLD_TAKEOFF_VZ_KP;
      this.pidVZ.pid.ki = POSHOLD_TAKEOFF_VZ_KI;
      thrustRaw = runPid(state->velocity.z, &this.pidVZ, setpoint_velocity.z, DT);
      if (posholdRuntimeIsTakeoffActive() &&
          state->position.z < 0.012f && state->velocity.z < 0.04f &&
          this.pidVZ.pid.integ > 0.16f) {
        this.pidVZ.pid.integ = 0.16f;
        this.pidVZ.pid.outI = this.pidVZ.pid.ki * this.pidVZ.pid.integ;
        thrustRaw = constrain(this.pidVZ.pid.outP + this.pidVZ.pid.outI + this.pidVZ.pid.outD,
                              -this.pidVZ.pid.outputLimit,
                              this.pidVZ.pid.outputLimit);
      }
    }
    /* Battery-voltage-linearized collective centered on real-time hover thrust:
     * loop vertical acceleration gain is invariant from 4.2V full down to 3.0V sagging cells. */
    float commandedThrust = hoverThrustCenter + thrustRaw * thrustScale * vScale;
    if (state->position.z < 0.145f) {
      const float baseHover = (posholdLandingActive && posholdLastAirborneThrust >= 28000.0f)
                                  ? posholdLastAirborneThrust
                                  : hoverThrustCenter;
      const float geZ = fmaxf(0.0f, state->position.z);
      const float geFrac = constrain((0.145f - geZ) / (0.145f - 0.030f), 0.0f, 1.0f);
      const float geComp = (0.065f * geFrac + 0.085f * geFrac * geFrac) * baseHover;
      if (posholdLandingActive) {
        commandedThrust -= geComp;
      } else if (posholdRuntimeIsTakeoffActive() &&
                 posholdRuntimeIsTakeoffUnweighted() &&
                 (state->velocity.z >= 0.045f || state->position.z >= 0.012f)) {
        /* Symmetric in-ground-effect (IGE) cushion relief from exact breakaway (0..14.5cm):
         * matches measured breakaway IGE lift so handoff is bumpless even when breakaway
         * latches at z=4..11mm and climb velocity never pops to +0.50 m/s. */
        commandedThrust -= 0.78f * geComp;
      }
    }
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
      const float rampStart = constrain(0.84f * hoverThrustCenter, 24000.0f, 44000.0f);
      const float rampTop = constrain(1.06f * hoverThrustCenter, 33000.0f, 57000.0f);
      const float rampCeiling = rampStart + progress * (rampTop - rampStart);
      if (*thrust > rampCeiling) {
        *thrust = rampCeiling;
      }
      posholdTakeoffRampSteps--;
    }

    if (posholdLandingActive) {
      if (!posholdTouchdownSpoolActive && state->position.z <= 0.065f &&
          state->position.z >= 0.0f) {
        const float minFloorCap = 0.58f * hoverThrustCenter;
        const float nearFloorCap = *thrust + 200.0f;
        if (nearFloorCap < posholdLandingCeiling &&
            nearFloorCap >= minFloorCap) {
          posholdLandingCeiling = nearFloorCap;
        }
      }
      if (posholdTouchdownSpoolActive) {
        if (!posholdTouchdownSpoolApplied) {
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
      if (setpoint->mode.z == modeAbs && state->position.z > 0.18f &&
          fabsf(setpoint->velocity.z) < 0.02f &&
          fabsf(state->velocity.z) < 0.07f &&
          fabsf(dvxFilt) < 1.20f && fabsf(dvyFilt) < 1.20f &&
          fabsf(state->attitude.roll) < 3.5f && fabsf(state->attitude.pitch) < 3.5f) {
        const float normSample = constrain(*thrust / vScale, 28000.0f, 49000.0f);
        const float boundedDiff =
            constrain(normSample - posholdHoverThrustNorm, -3000.0f, 3000.0f);
        const float deltaNorm = 0.03f * boundedDiff;
        posholdHoverThrustNorm += deltaNorm;
        if (this.pidVZ.pid.ki > 0.1f) {
          this.pidVZ.pid.integ = constrain(
              this.pidVZ.pid.integ - deltaNorm / (this.pidVZ.pid.ki * thrustScale),
              -this.pidVZ.pid.iLimit, this.pidVZ.pid.iLimit);
        }
        posholdLearnedHoverThrust = constrain(posholdHoverThrustNorm * vScale, 28500.0f, 55500.0f);
        const uint32_t lastFlowTickNow = estimatorKalmanGetLastFlowTick();
        const bool flowFreshForPdca =
            (lastFlowTickNow != 0U) &&
            ((uint32_t)(xTaskGetTickCount() - lastFlowTickNow) <= (uint32_t)pdMS_TO_TICKS(25));
        if (posholdRuntimeIsXYLockedHover() &&
            flowFreshForPdca &&
            state->position.z >= 0.24f &&
            fabsf(state_body_vx) < 0.065f && fabsf(state_body_vy) < 0.065f &&
            fabsf(state->velocity.z) < 0.055f &&
            fabsf(dvxFilt) < 0.65f && fabsf(dvyFilt) < 0.65f &&
            fabsf(state->attitude.roll) < 2.8f && fabsf(state->attitude.pitch) < 2.8f) {
          posholdCalibNotifyHoverSample();
          posholdPdcaRecordHoverSample(normSample, posholdTrimRollDeg, posholdTrimPitchDeg);
        }
      }
    }
    return;
  }

  /* Unified voltage-compensated vertical Z controller for ALTHOLD_MODE
   * (Baro-only, ToF-only, and height-domain Baro+ToF fusion). Leaves attitude->roll
   * and attitude->pitch untouched for pilot right-stick + trim attitude control. */
  if (get_flight_mode() == ALTHOLD_MODE) {
    posholdGainsActive = true;
    const bool tofActive = positionEstimatorAltitudeIsTofActive();
    const float vScaleNow = posholdControllerGetVbatScale();

    if (posholdLandingActive && !posholdLandingApplied) {
      pidReset(&this.pidZ.pid);
      const float baseHover = (posholdLastAirborneThrust >= 28000.0f)
                                  ? posholdLastAirborneThrust
                                  : posholdEstimateHoverThrustSeed();
      altholdLandingBaseNorm =
          constrain(baseHover / fmaxf(vScaleNow, 0.76f), 30000.0f, 48000.0f);
      posholdLandingCeiling = constrain(altholdLandingBaseNorm * vScaleNow + 2400.0f,
                                        29000.0f, 60000.0f);
      altholdLandingSteps = 0U;
      altholdFloorStallLatched = false;
      posholdLandingApplied = true;
      posholdTouchdownSpoolApplied = false;
    } else if (!posholdLandingActive) {
      altholdLandingSteps = 0U;
      altholdFloorStallLatched = false;
      posholdLandingApplied = false;
      posholdTouchdownSpoolApplied = false;
    }

    if (setpoint->mode.z == modeDisable) {
      posholdTakeoffProbeActive = false;
      posholdTakeoffProbeTicks = 0U;
      *thrust = setpoint->thrust;
      return;
    }

    float setpointVz = setpoint->velocity.z;
    if (setpoint->mode.z == modeAbs) {
      this.pidZ.pid.kp = tofActive ? 1.55f : 1.15f;
      this.pidZ.pid.ki = 0.0f;
      this.pidZ.pid.integ = 0.0f;
      const float zLimit = fmaxf(zVelMax, 0.5f) * velMaxOverhead;
      setpointVz = constrain(
          this.pidZ.pid.kp * (setpoint->position.z - state->position.z) + setpoint->velocity.z,
          -zLimit, zLimit);
    } else {
      setpointVz = constrain(setpoint->velocity.z, -0.60f, 0.60f);
    }

    const float vScale = posholdControllerGetVbatScale();
    const float hoverThrustCenter = posholdEstimateHoverThrustSeed();

    /* Smooth ~0.24s liftoff unweighting ramp before closed-loop pidVZ engagement. */
    if (posholdRuntimeIsTakeoffActive() && !posholdLandingActive &&
        !posholdRuntimeIsTakeoffUnweighted()) {
      if (!posholdTakeoffProbeActive) {
        posholdTakeoffProbeActive = true;
        posholdTakeoffProbeTicks = 0U;
        posholdTakeoffProbeThrust =
            constrain(0.72f * hoverThrustCenter, POSHOLD_PROBE_START_THRUST, 44000.0f);
      }
      posholdTakeoffProbeTicks++;
      const float probeCeil =
          constrain(1.02f * hoverThrustCenter, 30500.0f, POSHOLD_PROBE_MAX_THRUST);
      const float probeRate = 0.88f * hoverThrustCenter;
      posholdTakeoffProbeThrust = constrain(
          posholdTakeoffProbeThrust + probeRate * DT,
          POSHOLD_PROBE_START_THRUST, probeCeil);
      this.pidVZ.pid.integ = 0.0f;
      *thrust = posholdTakeoffProbeThrust;
      posholdLastAirborneThrust = posholdTakeoffProbeThrust;
      return;
    }

    if (posholdTakeoffProbeActive && !posholdLandingActive) {
      this.pidVZ.pid.integ = 0.0f;
      posholdTakeoffRampSteps = 0U;
      posholdTakeoffProbeActive = false;
      posholdTakeoffProbeTicks = 0U;
    }

    this.pidVZ.pid.outputLimit = (UINT16_MAX / 2 / thrustScale);
    float thrustRaw = 0.0f;
    bool baroSurfaceContactNow = false;
    if (posholdLandingActive) {
      if (altholdLandingSteps < 60000U) {
        altholdLandingSteps++;
      }
      this.pidVZ.pid.kp = 23.0f;
      this.pidVZ.pid.ki = POSHOLD_TAKEOFF_VZ_KI;
      if (tofActive) {
        if (state->position.z <= 0.095f &&
            state->velocity.z > -0.095f && !posholdTouchdownSpoolActive) {
          this.pidVZ.pid.integ = constrain(this.pidVZ.pid.integ - 0.55f * DT,
                                           -this.pidVZ.pid.iLimit,
                                           this.pidVZ.pid.iLimit);
        }
      } else if (!posholdTouchdownSpoolActive && altholdLandingSteps >= 55U) {
        const bool vzStalled =
            (fabsf(state->velocity.z) <= 0.068f) &&
            ((setpointVz - state->velocity.z) < -0.040f);
        const bool floorNormalImpact =
            (state->position.z <= 0.16f) &&
            isfinite(state->acc.z) && (state->acc.z >= 0.14f) &&
            (state->velocity.z > -0.20f);
        baroSurfaceContactNow = vzStalled || floorNormalImpact;
        if (baroSurfaceContactNow) {
          /* Baro-only / ToF-fallback floor-contact unload: shed collective smoothly
           * through ground-effect cushion without allowing a floor-bounce thrust spike. */
          this.pidVZ.pid.integ = constrain(this.pidVZ.pid.integ - 1.25f * DT,
                                           -this.pidVZ.pid.iLimit,
                                           this.pidVZ.pid.iLimit);
        }
      }
      const float savedVzInteg = this.pidVZ.pid.integ;
      (void)runPid(state->velocity.z, &this.pidVZ, setpointVz, DT);
      const float rawDelta = this.pidVZ.pid.integ - savedVzInteg;
      /* Allow full descent rate tracking in free air while blocking upward bounce windup
       * once near-ground / floor contact begins. */
      float kiScale = POSHOLD_LANDING_VZ_KI_SCALE;
      if (!tofActive) {
        if (baroSurfaceContactNow || altholdFloorStallLatched || state->position.z <= 0.18f) {
          kiScale = (rawDelta < 0.0f) ? 0.90f : 0.0f;
        } else {
          kiScale = (rawDelta < 0.0f) ? 0.65f : 0.35f;
        }
      }
      this.pidVZ.pid.integ = constrain(savedVzInteg + kiScale * rawDelta,
                                       -this.pidVZ.pid.iLimit,
                                       this.pidVZ.pid.iLimit);
      this.pidVZ.pid.outP = 23.0f * this.pidVZ.pid.error;
      this.pidVZ.pid.outI = this.pidVZ.pid.ki * this.pidVZ.pid.integ;
      thrustRaw = constrain(this.pidVZ.pid.outP + this.pidVZ.pid.outI,
                            -this.pidVZ.pid.outputLimit,
                            this.pidVZ.pid.outputLimit);
    } else {
      this.pidVZ.pid.kp = tofActive ? POSHOLD_TAKEOFF_VZ_KP : 19.0f;
      this.pidVZ.pid.ki = tofActive ? POSHOLD_TAKEOFF_VZ_KI : 12.0f;
      thrustRaw = runPid(state->velocity.z, &this.pidVZ, setpointVz, DT);
      if (tofActive && posholdRuntimeIsTakeoffActive() &&
          state->position.z < 0.012f && state->velocity.z < 0.04f &&
          this.pidVZ.pid.integ > 0.16f) {
        this.pidVZ.pid.integ = 0.16f;
        this.pidVZ.pid.outI = this.pidVZ.pid.ki * this.pidVZ.pid.integ;
        thrustRaw = constrain(this.pidVZ.pid.outP + this.pidVZ.pid.outI + this.pidVZ.pid.outD,
                              -this.pidVZ.pid.outputLimit,
                              this.pidVZ.pid.outputLimit);
      }
    }

    float commandedThrust = hoverThrustCenter + thrustRaw * thrustScale * vScale;
    /* Apply height-indexed IGE ground-effect relief ONLY when ToF provides true mm floor distance. */
    if (tofActive && state->position.z < 0.145f) {
      const float baseHover = (posholdLandingActive && posholdLastAirborneThrust >= 28000.0f)
                                  ? posholdLastAirborneThrust
                                  : hoverThrustCenter;
      const float geZ = fmaxf(0.0f, state->position.z);
      const float geFrac = constrain((0.145f - geZ) / (0.145f - 0.030f), 0.0f, 1.0f);
      const float geComp = (0.065f * geFrac + 0.085f * geFrac * geFrac) * baseHover;
      if (posholdLandingActive) {
        commandedThrust -= geComp;
      } else if (posholdRuntimeIsTakeoffActive() &&
                 posholdRuntimeIsTakeoffUnweighted() &&
                 (state->velocity.z >= 0.045f || state->position.z >= 0.012f)) {
        commandedThrust -= 0.78f * geComp;
      }
    }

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
      const float rampStart = constrain(0.84f * hoverThrustCenter, 24000.0f, 44000.0f);
      const float rampTop = constrain(1.06f * hoverThrustCenter, 33000.0f, 57000.0f);
      const float rampCeiling = rampStart + progress * (rampTop - rampStart);
      if (*thrust > rampCeiling) {
        *thrust = rampCeiling;
      }
      posholdTakeoffRampSteps--;
    }

    if (posholdLandingActive) {
      const float dynLandingHover =
          constrain(altholdLandingBaseNorm * vScale, 28500.0f, 56500.0f);
      if (!posholdTouchdownSpoolActive) {
        if (!tofActive && altholdFloorStallLatched && state->velocity.z < -0.15f) {
          /* Re-enable full braking ceiling if descending off an elevated obstacle/step. */
          altholdFloorStallLatched = false;
        }
        if (!altholdFloorStallLatched) {
          /* Dynamically track Vbat sag during mid-air descent so braking never starves. */
          posholdLandingCeiling =
              constrain(dynLandingHover + 2400.0f, 29000.0f, 60000.0f);
        }
        if (tofActive && state->position.z <= 0.065f && state->position.z >= 0.0f) {
          const float minFloorCap = 0.58f * hoverThrustCenter;
          const float nearFloorCap = *thrust + 200.0f;
          if (nearFloorCap < posholdLandingCeiling && nearFloorCap >= minFloorCap) {
            posholdLandingCeiling = nearFloorCap;
          }
        } else if (!tofActive && (baroSurfaceContactNow || altholdFloorStallLatched)) {
          const float minBaroFloorCap = 0.52f * dynLandingHover;
          const float contactCap = fmaxf(*thrust + 120.0f, minBaroFloorCap);
          if (*thrust <= 0.90f * dynLandingHover) {
            altholdFloorStallLatched = true;
          }
          if (altholdFloorStallLatched && contactCap < posholdLandingCeiling) {
            posholdLandingCeiling = contactCap;
          }
        }
      }
      if (posholdTouchdownSpoolActive) {
        if (!posholdTouchdownSpoolApplied) {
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
        posholdLastAirborneThrust += 0.10f * (*thrust - posholdLastAirborneThrust);
      }
      if (setpoint->mode.z == modeAbs && state->position.z > 0.24f &&
          fabsf(setpoint->velocity.z) < 0.02f &&
          fabsf(state->velocity.z) < 0.08f &&
          fabsf(state->attitude.roll) < 3.5f && fabsf(state->attitude.pitch) < 3.5f) {
        const float normSample = constrain(*thrust / vScale, 28000.0f, 49000.0f);
        const float boundedDiff =
            constrain(normSample - altholdHoverThrustNorm, -3200.0f, 3200.0f);
        const float deltaNorm = 0.06f * boundedDiff;
        altholdHoverThrustNorm += deltaNorm;
        if (this.pidVZ.pid.ki > 0.1f) {
          this.pidVZ.pid.integ = constrain(
              this.pidVZ.pid.integ - deltaNorm / (this.pidVZ.pid.ki * thrustScale),
              -this.pidVZ.pid.iLimit, this.pidVZ.pid.iLimit);
        }
        posholdLearnedHoverThrust = constrain(altholdHoverThrustNorm * vScale, 28500.0f, 55500.0f);
      }
    }
    return;
  }

  if (posholdGainsActive) {
    this.pidX.pid.kp = this.pidX.init.kp;
    this.pidX.pid.ki = this.pidX.init.ki;
    this.pidY.pid.kp = this.pidY.init.kp;
    this.pidY.pid.ki = this.pidY.init.ki;
    this.pidVX.pid.kp = this.pidVX.init.kp;
    this.pidVX.pid.ki = this.pidVX.init.ki;
    this.pidVX.pid.kd = this.pidVX.init.kd;
    this.pidVX.pid.iLimit = DEFAULT_PID_INTEGRATION_LIMIT;
    this.pidVY.pid.kp = this.pidVY.init.kp;
    this.pidVY.pid.ki = this.pidVY.init.ki;
    this.pidVY.pid.kd = this.pidVY.init.kd;
    this.pidVY.pid.iLimit = DEFAULT_PID_INTEGRATION_LIMIT;
    this.pidVZ.pid.kp = this.pidVZ.init.kp;
    this.pidVZ.pid.ki = this.pidVZ.init.ki;
    posholdTakeoffProbeActive = false;
    posholdGainsActive = false;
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
  posholdVelFilterValid = false;
  posholdVelDerivValid = false;
  posholdPrevXYClosedLoop = false;
}

void positionControllerResetPosZPID(void)
{
  pidReset(&this.pidZ.pid);
}

void positionControllerResetZPID(void)
{
  pidReset(&this.pidZ.pid);
  pidReset(&this.pidVZ.pid);
  altholdLandingSteps = 0U;
  altholdFloorStallLatched = false;
  posholdLandingApplied = false;
  posholdTouchdownSpoolApplied = false;
  posholdLastAirborneThrust = 0.0f;
  posholdLandingCeiling = 0.0f;
  if (get_flight_mode() == POSHOLD_MODE || get_flight_mode() == ALTHOLD_MODE) {
    posholdTakeoffRampSteps = POSHOLD_TAKEOFF_RAMP_STEPS;
    posholdTakeoffProbeActive = false;
    posholdTakeoffProbeTicks = 0U;
    posholdTakeoffProbeThrust = POSHOLD_PROBE_START_THRUST;
    /* Collective is centered directly on voltage-normalized hoverThrustCenter,
     * so pidVZ integral starts cleanly at 0.0 across all 4.2V..3.0V battery states. */
    this.pidVZ.pid.integ = 0.0f;
    posholdDobFilterValid = false;
    posholdPlumbTrimPitchDeg = 0.0f;
    posholdPlumbTrimRollDeg = 0.0f;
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
  posholdVelFilterValid = false;
  posholdVelDerivValid = false;
  posholdPrevXYClosedLoop = false;
  posholdDobFilterValid = false;
  posholdPlumbTrimPitchDeg = 0.0f;
  posholdPlumbTrimRollDeg = 0.0f;
  posholdTakeoffRampSteps = 0U;
  posholdTakeoffProbeActive = false;
  posholdTakeoffProbeTicks = 0U;
  posholdTakeoffProbeThrust = POSHOLD_PROBE_START_THRUST;
  posholdLandingActive = false;
  posholdTouchdownSpoolActive = false;
  altholdLandingSteps = 0U;
  altholdFloorStallLatched = false;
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
