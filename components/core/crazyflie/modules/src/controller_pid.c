
#include "stabilizer.h"
#include "stabilizer_types.h"

#include "attitude_controller.h"
#include "pid.h"
#include "sensfusion6.h"
#include "position_controller.h"
#include "controller_pid.h"
#include "crtp_commander.h"
#include "poshold_state.h"

#include "log.h"
#include "debug_cf.h"
#include "param.h"
#include "math3d.h"
#include "num.h"

#define ATTITUDE_UPDATE_DT    (float)(1.0f/ATTITUDE_RATE)

static bool tiltCompensationEnabled = false;

static attitude_t attitudeDesired;
static attitude_t rateDesired;
static float actuatorThrust;

static float cmd_thrust;
static float cmd_roll;
static float cmd_pitch;
static float cmd_yaw;
static float r_roll;
static float r_pitch;
static float r_yaw;
static float accelz;
static stab_mode_t posholdPrevModeX;
static stab_mode_t posholdPrevModeY;
static stab_mode_t posholdPrevModeZ;
static bool posholdPrevModeValid = false;

extern PidObject pidRollRate;
extern PidObject pidPitchRate;
extern PidObject pidYawRate;
extern PidObject pidRoll;
extern PidObject pidPitch;

/* Empirical Tiny-Drone V1.0 camera hover torque trim seeds (~85% of steady hover
 * cmd_roll=+2600, cmd_pitch=-10800, cmd_yaw=+3400 observed across flight logs),
 * continuously refined during steady hands-off POSHOLD hover. */
static bool posholdHoverTrimInited = false;
static float posholdHoverRollRateInteg = 0.0f;
static float posholdHoverPitchRateInteg = 0.0f;
static float posholdHoverYawRateInteg = 0.0f;

static void posholdEnsureHoverTrimInit(void)
{
  if (!posholdHoverTrimInited) {
    posholdHoverRollRateInteg = 4200.0f / (float)PID_ROLL_RATE_KI;
    posholdHoverPitchRateInteg = -5000.0f / (float)PID_PITCH_RATE_KI;
    posholdHoverYawRateInteg = -1200.0f / (float)PID_YAW_RATE_KI;
    posholdHoverTrimInited = true;
  }
}

void controllerPidGetLastCommand(float *thrust, float *roll, float *pitch, float *yaw)
{
  if (thrust) *thrust = cmd_thrust;
  if (roll) *roll = cmd_roll;
  if (pitch) *pitch = cmd_pitch;
  if (yaw) *yaw = cmd_yaw;
}

void controllerPidInit(void)
{
  attitudeControllerInit(ATTITUDE_UPDATE_DT);
  positionControllerInit();
}

bool controllerPidTest(void)
{
  bool pass = true;

  pass &= attitudeControllerTest();
  DEBUG_PRINTD("controller_Pid_Test = %d", pass);

  return pass;
}

static float capAngle(float angle) {
  float result = angle;

  while (result > 180.0f) {
    result -= 360.0f;
  }

  while (result < -180.0f) {
    result += 360.0f;
  }

  return result;
}

void controllerPid(control_t *control, setpoint_t *setpoint,
                                         const sensorData_t *sensors,
                                         const state_t *state,
                                         const uint32_t tick)
{
  if (get_flight_mode() == POSHOLD_MODE) {
    if (!posholdPrevModeValid) {
      posholdPrevModeX = setpoint->mode.x;
      posholdPrevModeY = setpoint->mode.y;
      posholdPrevModeZ = setpoint->mode.z;
      posholdPrevModeValid = true;
    } else {
      if (setpoint->mode.x != posholdPrevModeX ||
          setpoint->mode.y != posholdPrevModeY) {
        if (posholdPrevModeX == modeDisable || posholdPrevModeY == modeDisable ||
            setpoint->mode.x == modeDisable || setpoint->mode.y == modeDisable) {
          positionControllerResetXYPID();
        } else {
          /* Switching between modeVelocity and modeAbs in mid-air: keep
           * pidVX/pidVY integrators so learned CG/wind trim is preserved. */
          positionControllerResetPosXYPID();
        }
      }
      if (setpoint->mode.z != posholdPrevModeZ) {
        if (posholdPrevModeZ == modeDisable || setpoint->mode.z == modeDisable) {
          positionControllerResetZPID();
          if (posholdPrevModeZ == modeDisable && setpoint->mode.z != modeDisable) {
            posholdEnsureHoverTrimInit();
            attitudeControllerResetAllPID();
            pidRollRate.integ = posholdHoverRollRateInteg;
            pidPitchRate.integ = posholdHoverPitchRateInteg;
            pidYawRate.integ = posholdHoverYawRateInteg;
            attitudeDesired.yaw = state->attitude.yaw;
          }
        } else {
          /* Switching modeAbs <-> modeVelocity in mid-air (HOVER -> LANDING):
           * reset outer pidZ only and preserve pidVZ battery-hover integral. */
          positionControllerResetPosZPID();
        }
      }
      posholdPrevModeX = setpoint->mode.x;
      posholdPrevModeY = setpoint->mode.y;
      posholdPrevModeZ = setpoint->mode.z;
    }
    /* Expand yaw rate integral headroom (±8350 counts vs stock ±2784) in POSHOLD
     * so brushed-motor yaw torque asymmetry (~6400 counts in 103526/103658) holds
     * heading with zero steady-state yaw wander, while keeping gentle liftoff seed. */
    pidYawRate.iLimit = 500.0f;
  } else {
    if (posholdPrevModeValid) {
      pidYawRate.iLimit = PID_YAW_RATE_INTEGRATION_LIMIT;
    }
    posholdPrevModeValid = false;
  }

  if (RATE_DO_EXECUTE(ATTITUDE_RATE, tick)) {
    // Rate-controled YAW is moving YAW angle setpoint
    if (setpoint->mode.yaw == modeVelocity) {
       attitudeDesired.yaw += setpoint->attitudeRate.yaw * ATTITUDE_UPDATE_DT;
       if (get_flight_mode() == POSHOLD_MODE) {
         /* 1:1 Crazyflie yawMaxDelta guard: prevent yaw error windup from
          * saturating cmd_yaw (±32767) and starving diagonal motors. */
         const float yawMaxDelta = 10.0f;
         const float delta = capAngle(attitudeDesired.yaw - state->attitude.yaw);
         if (delta > yawMaxDelta) {
           attitudeDesired.yaw = state->attitude.yaw + yawMaxDelta;
         } else if (delta < -yawMaxDelta) {
           attitudeDesired.yaw = state->attitude.yaw - yawMaxDelta;
         }
       }
    } else {
      attitudeDesired.yaw = setpoint->attitude.yaw;
    }

    attitudeDesired.yaw = capAngle(attitudeDesired.yaw);
  }

  if (RATE_DO_EXECUTE(POSITION_RATE, tick)) {
    positionController(&actuatorThrust, &attitudeDesired, setpoint, state);
  }

  if (RATE_DO_EXECUTE(ATTITUDE_RATE, tick)) {
    // Switch between manual and automatic position control
    if (setpoint->mode.z == modeDisable) {
      actuatorThrust = setpoint->thrust;
    }
    if (setpoint->mode.x == modeDisable || setpoint->mode.y == modeDisable) {
      attitudeDesired.roll = setpoint->attitude.roll;
      attitudeDesired.pitch = setpoint->attitude.pitch;
    }

    attitudeControllerCorrectAttitudePID(state->attitude.roll, state->attitude.pitch, state->attitude.yaw,
                                attitudeDesired.roll, attitudeDesired.pitch, attitudeDesired.yaw,
                                &rateDesired.roll, &rateDesired.pitch, &rateDesired.yaw);

    if (get_flight_mode() == POSHOLD_MODE) {
      /* Eliminate 5x staircase spikes from 100 Hz EKF yaw feeding 500 Hz
       * unfiltered PID_YAW_KD (which saturated cmd_yaw to +-32767 during climb).
       * Inner pidYawRate still damps true 500 Hz gyro.z directly. */
      const float yawErr = capAngle(attitudeDesired.yaw - state->attitude.yaw);
      rateDesired.yaw = (float)PID_YAW_KP * yawErr;
      if (rateDesired.yaw > 90.0f) rateDesired.yaw = 90.0f;
      if (rateDesired.yaw < -90.0f) rateDesired.yaw = -90.0f;

      /* Stiffer outer attitude leveling during TAKEOFF climb (5.3 + 1.9 = 7.2)
       * so +-3500-count battery placement CG shifts stay within <0.8 deg at liftoff. */
      if (posholdRuntimeIsTakeoffActive() && actuatorThrust >= 36000.0f) {
        rateDesired.roll += 1.9f * (attitudeDesired.roll - state->attitude.roll);
        rateDesired.pitch += 1.9f * (attitudeDesired.pitch - state->attitude.pitch);
      }

      /* Prevent ground-tilt integrator windup while skids are still bearing weight. */
      if (setpoint->mode.z != modeDisable && actuatorThrust < 36000.0f &&
          state->position.z < 0.025f) {
        posholdEnsureHoverTrimInit();
        pidRoll.integ = 0.0f;
        pidPitch.integ = 0.0f;
        pidRollRate.integ = posholdHoverRollRateInteg;
        pidPitchRate.integ = posholdHoverPitchRateInteg;
        pidYawRate.integ = posholdHoverYawRateInteg;
      }
    }

    // For roll and pitch, if velocity mode, overwrite rateDesired with the setpoint
    // value. Also reset the PID to avoid error buildup, which can lead to unstable
    // behavior if level mode is engaged later
    if (setpoint->mode.roll == modeVelocity) {
      rateDesired.roll = setpoint->attitudeRate.roll;
      attitudeControllerResetRollAttitudePID();
    }
    if (setpoint->mode.pitch == modeVelocity) {
      rateDesired.pitch = setpoint->attitudeRate.pitch;
      attitudeControllerResetPitchAttitudePID();
    }

    // TODO: Investigate possibility to subtract gyro drift.
    attitudeControllerCorrectRatePID(sensors->gyro.x, -sensors->gyro.y, sensors->gyro.z,
                             rateDesired.roll, rateDesired.pitch, rateDesired.yaw);

    if (get_flight_mode() == POSHOLD_MODE &&
        posholdRuntimeIsTakeoffActive() && actuatorThrust >= 36000.0f) {
      /* Fast bumpless CG-trim integral convergence during TAKEOFF climb
       * (effective Ki = 440 * 1.64 = 721.6 without mutating pid->ki scale). */
      const float extraDt = 0.64f * ATTITUDE_UPDATE_DT;
      pidRollRate.integ = constrain(
          pidRollRate.integ + pidRollRate.error * extraDt,
          -pidRollRate.iLimit, pidRollRate.iLimit);
      pidPitchRate.integ = constrain(
          pidPitchRate.integ + pidPitchRate.error * extraDt,
          -pidPitchRate.iLimit, pidPitchRate.iLimit);
    }

    if (get_flight_mode() == POSHOLD_MODE &&
        setpoint->mode.z != modeDisable && actuatorThrust >= 36000.0f &&
        !(posholdRuntimeIsLandingProtectionActive() &&
          (posholdRuntimeIsTouchdownSpoolActive() || state->position.z <= 0.038f))) {
      /* Faster bumpless yaw-rate integral convergence in airborne POSHOLD
       * (effective Ki_yaw = 16.7 * 2.5 = 41.75 without mutating pidYawRate.ki)
       * so heading holds tightly whether motor yaw asymmetry is +200 or +6400. */
      const float extraYawDt = 1.5f * ATTITUDE_UPDATE_DT;
      pidYawRate.integ = constrain(
          pidYawRate.integ + pidYawRate.error * extraYawDt,
          -pidYawRate.iLimit, pidYawRate.iLimit);
    }

    attitudeControllerGetActuatorOutput(&control->roll,
                                        &control->pitch,
                                        &control->yaw);

    control->yaw = -control->yaw;

    float posholdEffectiveThrust = actuatorThrust;
    if (get_flight_mode() == POSHOLD_MODE && !tiltCompensationEnabled &&
        setpoint->mode.z != modeDisable &&
        !posholdRuntimeIsLandingProtectionActive() &&
        !posholdRuntimeIsSpinupActive()) {
      const float cosTilt =
          cosf(radians(state->attitude.roll)) * cosf(radians(state->attitude.pitch));
      const float invCos = 1.0f / ((cosTilt > 0.90f) ? cosTilt : 0.90f);
      posholdEffectiveThrust = actuatorThrust * invCos;
      if (posholdEffectiveThrust > 60000.0f && actuatorThrust <= 60000.0f) {
        posholdEffectiveThrust = 60000.0f;
      }
    }

    if (get_flight_mode() == POSHOLD_MODE) {
      /* Roll/pitch-priority mixer headroom guard on yaw: allows up to +-11000
       * in hover (+-9500 in climb) for steady brushed-motor yaw trim (~6400),
       * while automatically trimming yaw whenever high collective + roll/pitch
       * on a sagging battery would otherwise saturate m3 at 65535. */
      const float baseYawCap = posholdRuntimeIsTakeoffActive() ? 9500.0f : 11000.0f;
      const float peakRP = posholdEffectiveThrust +
                           0.5f * fabsf((float)control->roll) +
                           0.5f * fabsf((float)control->pitch);
      float yawHeadroom = 64800.0f - peakRP;
      if (yawHeadroom < 3000.0f) yawHeadroom = 3000.0f;
      const float yawCap = (yawHeadroom < baseYawCap) ? yawHeadroom : baseYawCap;
      if ((float)control->yaw > yawCap) control->yaw = (int16_t)yawCap;
      if ((float)control->yaw < -yawCap) control->yaw = (int16_t)(-yawCap);

      /* Prevent uneven skid floor contact during landing (<3.8cm or spool-down)
       * from slamming cmd_roll/cmd_pitch to +-32767 (seen in 201740 & 201912
       * when battery=3.3-3.5V keeps landing thrust at 37000-46000 > 35000). */
      if (posholdRuntimeIsLandingProtectionActive() &&
          (posholdRuntimeIsTouchdownSpoolActive() || state->position.z <= 0.038f)) {
        posholdEnsureHoverTrimInit();
        const float trimRoll = posholdHoverRollRateInteg * (float)PID_ROLL_RATE_KI;
        const float trimPitch = posholdHoverPitchRateInteg * (float)PID_PITCH_RATE_KI;
        const float maxDelta = posholdRuntimeIsTouchdownSpoolActive() ? 3200.0f : 4800.0f;
        float rCmd = (float)control->roll;
        float pCmd = (float)control->pitch;
        if (rCmd > trimRoll + maxDelta) rCmd = trimRoll + maxDelta;
        if (rCmd < trimRoll - maxDelta) rCmd = trimRoll - maxDelta;
        if (pCmd > trimPitch + maxDelta) pCmd = trimPitch + maxDelta;
        if (pCmd < trimPitch - maxDelta) pCmd = trimPitch - maxDelta;
        control->roll = (int16_t)rCmd;
        control->pitch = (int16_t)pCmd;
        if (control->yaw > 3500) control->yaw = 3500;
        if (control->yaw < -3500) control->yaw = -3500;
        pidRollRate.integ = posholdHoverRollRateInteg;
        pidPitchRate.integ = posholdHoverPitchRateInteg;
      }

      /* Smoothly blend differential torque across skid unweighting / spool-down. */
      if (setpoint->mode.z != modeDisable && actuatorThrust < 35000.0f &&
          state->position.z < 0.03f) {
        float scale = (actuatorThrust - 16000.0f) / (35000.0f - 16000.0f);
        if (scale < 0.0f) scale = 0.0f;
        if (scale > 1.0f) scale = 1.0f;
        control->roll = (int16_t)((float)control->roll * scale);
        control->pitch = (int16_t)((float)control->pitch * scale);
        control->yaw = (int16_t)((float)control->yaw * scale);
      }

      /* Continuously refine learned CG torque trim in calm vertical climb or hands-off hover. */
      if (setpoint->mode.x == modeAbs && setpoint->mode.y == modeAbs &&
          setpoint->mode.z != modeDisable && !posholdRuntimeIsLandingProtectionActive() &&
          state->position.z > 0.20f &&
          fabsf(state->velocity.x) < 0.08f && fabsf(state->velocity.y) < 0.08f &&
          fabsf(state->velocity.z) < 0.24f &&
          fabsf(state->attitude.roll) < 2.5f && fabsf(state->attitude.pitch) < 2.5f) {
        posholdEnsureHoverTrimInit();
        const float alpha = 0.004f;
        posholdHoverRollRateInteg += alpha * (pidRollRate.integ - posholdHoverRollRateInteg);
        posholdHoverPitchRateInteg += alpha * (pidPitchRate.integ - posholdHoverPitchRateInteg);
        posholdHoverYawRateInteg += alpha * (pidYawRate.integ - posholdHoverYawRateInteg);
      }
    }

    cmd_thrust = control->thrust;
    cmd_roll = control->roll;
    cmd_pitch = control->pitch;
    cmd_yaw = control->yaw;
    r_roll = radians(sensors->gyro.x);
    r_pitch = -radians(sensors->gyro.y);
    r_yaw = radians(sensors->gyro.z);
    accelz = sensors->acc.z;
  }

  if (tiltCompensationEnabled)
  {
    control->thrust = actuatorThrust / sensfusion6GetInvThrustCompensationForTilt();
  }
  else if (get_flight_mode() == POSHOLD_MODE &&
           setpoint->mode.z != modeDisable &&
           !posholdRuntimeIsLandingProtectionActive() &&
           !posholdRuntimeIsSpinupActive())
  {
    const float cosTilt =
        cosf(radians(state->attitude.roll)) * cosf(radians(state->attitude.pitch));
    const float invCos = 1.0f / ((cosTilt > 0.90f) ? cosTilt : 0.90f);
    float compensated = actuatorThrust * invCos;
    if (compensated > 60000.0f && actuatorThrust <= 60000.0f) {
      compensated = 60000.0f;
    }
    control->thrust = compensated;
  }
  else
  {
    control->thrust = actuatorThrust;
  }

  if (get_flight_mode() == POSHOLD_MODE && posholdRuntimeIsSpinupActive() &&
      control->thrust > 0)
  {
    control->roll = 0;
    control->pitch = 0;
    control->yaw = 0;
    cmd_thrust = control->thrust;
    cmd_roll = 0;
    cmd_pitch = 0;
    cmd_yaw = 0;
    attitudeControllerResetAllPID();
    positionControllerResetAllPID();
    attitudeDesired.yaw = state->attitude.yaw;
    return;
  }

  if (control->thrust == 0)
  {
    control->thrust = 0;
    control->roll = 0;
    control->pitch = 0;
    control->yaw = 0;

    cmd_thrust = control->thrust;
    cmd_roll = control->roll;
    cmd_pitch = control->pitch;
    cmd_yaw = control->yaw;

    attitudeControllerResetAllPID();
    positionControllerResetAllPID();

    // Reset the calculated YAW angle for rate control
    attitudeDesired.yaw = state->attitude.yaw;
  }
}


LOG_GROUP_START(controller)
LOG_ADD(LOG_FLOAT, cmd_thrust, &cmd_thrust)
LOG_ADD(LOG_FLOAT, cmd_roll, &cmd_roll)
LOG_ADD(LOG_FLOAT, cmd_pitch, &cmd_pitch)
LOG_ADD(LOG_FLOAT, cmd_yaw, &cmd_yaw)
LOG_ADD(LOG_FLOAT, r_roll, &r_roll)
LOG_ADD(LOG_FLOAT, r_pitch, &r_pitch)
LOG_ADD(LOG_FLOAT, r_yaw, &r_yaw)
LOG_ADD(LOG_FLOAT, accelz, &accelz)
LOG_ADD(LOG_FLOAT, actuatorThrust, &actuatorThrust)
LOG_ADD(LOG_FLOAT, roll,      &attitudeDesired.roll)
LOG_ADD(LOG_FLOAT, pitch,     &attitudeDesired.pitch)
LOG_ADD(LOG_FLOAT, yaw,       &attitudeDesired.yaw)
LOG_ADD(LOG_FLOAT, rollRate,  &rateDesired.roll)
LOG_ADD(LOG_FLOAT, pitchRate, &rateDesired.pitch)
LOG_ADD(LOG_FLOAT, yawRate,   &rateDesired.yaw)
LOG_GROUP_STOP(controller)

PARAM_GROUP_START(controller)
PARAM_ADD(PARAM_UINT8, tiltComp, &tiltCompensationEnabled)
PARAM_GROUP_STOP(controller)
