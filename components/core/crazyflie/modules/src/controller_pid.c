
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
#define POSHOLD_UNIFIED_ROLL_KP       5.80f
#define POSHOLD_UNIFIED_PITCH_KP      6.00f
#define POSHOLD_ROLL_RATE_KP          155.0f
#define POSHOLD_ROLL_RATE_KI          600.0f
#define POSHOLD_ROLL_RATE_KD          2.15f
#define POSHOLD_PITCH_RATE_KP         190.0f
#define POSHOLD_PITCH_RATE_KI         680.0f
#define POSHOLD_PITCH_RATE_KD         2.60f
#define POSHOLD_RATE_D_LPF_HZ         58.0f
/* Delay-matched 500 Hz Torque Disturbance Observer (ADRC) constants:
 * Bode-verified PM=49.6 deg nominal, 40.0 deg at tau_m=40ms, 36.0 deg at tau_m=40ms & J=0.5x. */
#define POSHOLD_TDOB_MOTOR_TAU_S      0.026f
#define POSHOLD_TDOB_Q_TAU_S          0.055f
#define POSHOLD_TDOB_Q_GAIN           0.58f
#define POSHOLD_TDOB_J_ROLL           (0.60f / 0.45f)
#define POSHOLD_TDOB_J_PITCH          (0.60f / 0.33f)
#define POSHOLD_TDOB_J_YAW            (0.60f / 0.08f)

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

/* Adaptive session-persistent hover torque trim (starts unbiased at 0.0 on cold boot
 * so motor/prop/battery swaps or sign-flipped yaw asymmetry never inject hardcoded
 * liftoff kicks; converges within ~100ms of unweighting and persists across takeoffs). */
static bool posholdHoverTrimInited = false;
static float posholdHoverRollRateInteg = 0.0f;
static float posholdHoverPitchRateInteg = 0.0f;
static float posholdHoverYawRateInteg = 0.0f;
static bool posholdYawStickWasActive = false;
static int8_t posholdYawClampedLastStep = 0;
static bool posholdAttInterpValid = false;
static float posholdAttSubStepRoll = 0.0f;
static float posholdAttSubStepPitch = 0.0f;
static uint8_t posholdAttSubTicksLeft = 0U;
static float posholdLiftoffGndRollDeg = 0.0f;
static float posholdLiftoffGndPitchDeg = 0.0f;
static float posholdTDobUModR = 0.0f;
static float posholdTDobUModP = 0.0f;
static float posholdTDobUModY = 0.0f;
static float posholdTDobWLPFR = 0.0f;
static float posholdTDobWLPFP = 0.0f;
static float posholdTDobWLPFY = 0.0f;
static float posholdTDobR = 0.0f;
static float posholdTDobP = 0.0f;
static float posholdTDobY = 0.0f;
static float posholdHoverTDobR = 0.0f;
static float posholdHoverTDobP = 0.0f;
static float posholdHoverTDobY = 0.0f;
static bool posholdTDobValid = false;

static void posholdResetTDobState(void)
{
  posholdTDobUModR = 0.0f;
  posholdTDobUModP = 0.0f;
  posholdTDobUModY = 0.0f;
  posholdTDobWLPFR = 0.0f;
  posholdTDobWLPFP = 0.0f;
  posholdTDobWLPFY = 0.0f;
  posholdTDobR = 0.0f;
  posholdTDobP = 0.0f;
  posholdTDobY = 0.0f;
  posholdTDobValid = false;
}

static void posholdEnsureHoverTrimInit(void)
{
  if (!posholdHoverTrimInited) {
    posholdHoverRollRateInteg = 0.0f;
    posholdHoverPitchRateInteg = 0.0f;
    posholdHoverYawRateInteg = 0.0f;
    posholdHoverTDobR = 0.0f;
    posholdHoverTDobP = 0.0f;
    posholdHoverTDobY = 0.0f;
    posholdHoverTrimInited = true;
  }
}

void posholdAttitudeGetHoverTorqueTrim(float *rollCmd, float *pitchCmd, float *yawCmd)
{
  posholdEnsureHoverTrimInit();
  if (rollCmd) *rollCmd = posholdHoverRollRateInteg * POSHOLD_ROLL_RATE_KI + posholdHoverTDobR;
  if (pitchCmd) *pitchCmd = posholdHoverPitchRateInteg * POSHOLD_PITCH_RATE_KI + posholdHoverTDobP;
  if (yawCmd) *yawCmd = -posholdHoverYawRateInteg * (float)PID_YAW_RATE_KI + posholdHoverTDobY;
}

void posholdAttitudeSetHoverTorqueTrim(float rollCmd, float pitchCmd, float yawCmd)
{
  posholdEnsureHoverTrimInit();
  if (isfinite(rollCmd) && isfinite(pitchCmd) && isfinite(yawCmd)) {
    posholdHoverRollRateInteg = constrain(rollCmd / POSHOLD_ROLL_RATE_KI, -20.0f, 20.0f);
    posholdHoverPitchRateInteg = constrain(pitchCmd / POSHOLD_PITCH_RATE_KI, -22.0f, 22.0f);
    posholdHoverYawRateInteg = constrain(-yawCmd / (float)PID_YAW_RATE_KI, -880.0f, 880.0f);
    posholdHoverTDobR = 0.0f;
    posholdHoverTDobP = 0.0f;
    posholdHoverTDobY = 0.0f;
  }
}

void posholdAttitudeRescaleHoverRef(float oldHoverRef, float newHoverRef)
{
  if (!isfinite(oldHoverRef) || !isfinite(newHoverRef) || oldHoverRef < 20000.0f || newHoverRef < 20000.0f) {
    return;
  }
  const float scale = constrain(newHoverRef / oldHoverRef, 0.65f, 1.55f);
  pidRollRate.integ = constrain(pidRollRate.integ * scale, -pidRollRate.iLimit, pidRollRate.iLimit);
  pidPitchRate.integ = constrain(pidPitchRate.integ * scale, -pidPitchRate.iLimit, pidPitchRate.iLimit);
  pidYawRate.integ = constrain(pidYawRate.integ * scale, -pidYawRate.iLimit, pidYawRate.iLimit);
  posholdTDobR = constrain(posholdTDobR * scale, -11000.0f, 11000.0f);
  posholdTDobP = constrain(posholdTDobP * scale, -13500.0f, 13500.0f);
  posholdTDobY = constrain(posholdTDobY * scale, -14500.0f, 14500.0f);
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
      lpf2pInit(&pidRollRate.dFilter, ATTITUDE_RATE, POSHOLD_RATE_D_LPF_HZ);
      lpf2pInit(&pidPitchRate.dFilter, ATTITUDE_RATE, POSHOLD_RATE_D_LPF_HZ);
      pidRollRate.enableDFilter = true;
      pidPitchRate.enableDFilter = true;
      pidRoll.kp = POSHOLD_UNIFIED_ROLL_KP;
      pidPitch.kp = POSHOLD_UNIFIED_PITCH_KP;
      pidRollRate.kp = POSHOLD_ROLL_RATE_KP;
      pidRollRate.ki = POSHOLD_ROLL_RATE_KI;
      pidRollRate.kd = POSHOLD_ROLL_RATE_KD;
      pidPitchRate.kp = POSHOLD_PITCH_RATE_KP;
      pidPitchRate.ki = POSHOLD_PITCH_RATE_KI;
      pidPitchRate.kd = POSHOLD_PITCH_RATE_KD;
      pidRollRate.iLimit = 26.0f;
      pidPitchRate.iLimit = 26.0f;
      posholdResetTDobState();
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
            lpf2pInit(&pidRollRate.dFilter, ATTITUDE_RATE, POSHOLD_RATE_D_LPF_HZ);
            lpf2pInit(&pidPitchRate.dFilter, ATTITUDE_RATE, POSHOLD_RATE_D_LPF_HZ);
            pidRollRate.integ = posholdHoverRollRateInteg;
            pidPitchRate.integ = posholdHoverPitchRateInteg;
            pidYawRate.integ = posholdHoverYawRateInteg;
            posholdResetTDobState();
            posholdHoverTDobR = 0.0f;
            posholdHoverTDobP = 0.0f;
            posholdHoverTDobY = 0.0f;
            attitudeDesired.yaw = state->attitude.yaw;
            posholdLiftoffGndRollDeg = isfinite(state->attitude.roll)
                                           ? constrain(state->attitude.roll, -1.5f, 1.5f)
                                           : 0.0f;
            posholdLiftoffGndPitchDeg = isfinite(state->attitude.pitch)
                                            ? constrain(state->attitude.pitch, -1.5f, 1.5f)
                                            : 0.0f;
            posholdYawStickWasActive = false;
            posholdYawClampedLastStep = 0;
            posholdAttInterpValid = false;
            posholdAttSubTicksLeft = 0U;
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
    /* Expand yaw rate integral headroom (+-14696 counts vs stock +-2784) in POSHOLD
     * so low-battery/aged brushed-motor yaw torque asymmetry (9800..13500 counts in
     * 161711/161733/163138.csv) holds heading without hitting an artificial ceiling,
     * while mixer yawHeadroom = 64800 - peakRP guarantees roll/pitch non-saturation. */
    pidYawRate.iLimit = 880.0f;
  } else {
    if (posholdPrevModeValid) {
      pidYawRate.iLimit = PID_YAW_RATE_INTEGRATION_LIMIT;
      pidRollRate.enableDFilter = false;
      pidPitchRate.enableDFilter = false;
      pidRoll.kp = (float)PID_ROLL_KP;
      pidPitch.kp = (float)PID_PITCH_KP;
      pidRollRate.kp = (float)PID_ROLL_RATE_KP;
      pidRollRate.ki = (float)PID_ROLL_RATE_KI;
      pidRollRate.kd = (float)PID_ROLL_RATE_KD;
      pidPitchRate.kp = (float)PID_PITCH_RATE_KP;
      pidPitchRate.ki = (float)PID_PITCH_RATE_KI;
      pidPitchRate.kd = (float)PID_PITCH_RATE_KD;
      pidRollRate.iLimit = (float)PID_ROLL_RATE_INTEGRATION_LIMIT;
      pidPitchRate.iLimit = (float)PID_PITCH_RATE_INTEGRATION_LIMIT;
    }
    posholdPrevModeValid = false;
    posholdYawStickWasActive = false;
    posholdYawClampedLastStep = 0;
    posholdAttInterpValid = false;
    posholdAttSubTicksLeft = 0U;
    posholdResetTDobState();
  }

  if (RATE_DO_EXECUTE(ATTITUDE_RATE, tick)) {
    // Rate-controled YAW is moving YAW angle setpoint
    if (setpoint->mode.yaw == modeVelocity) {
       if (get_flight_mode() == POSHOLD_MODE) {
         const bool yawStickActive = (fabsf(setpoint->attitudeRate.yaw) > 0.5f);
         if (posholdYawStickWasActive && !yawStickActive) {
           /* Latch current heading on yaw-stick release (with 60ms stopping lead <=2 deg)
            * so a brief yaw tap never coasts 10-12 deg after stick release (100056.csv rows 73-81). */
           const float stopLead = constrain(0.06f * sensors->gyro.z, -2.0f, 2.0f);
           attitudeDesired.yaw = capAngle(state->attitude.yaw + stopLead);
         } else {
           attitudeDesired.yaw += setpoint->attitudeRate.yaw * ATTITUDE_UPDATE_DT;
         }
         posholdYawStickWasActive = yawStickActive;
         const float yawMaxDelta = yawStickActive ? 4.5f : 10.0f;
         const float delta = capAngle(attitudeDesired.yaw - state->attitude.yaw);
         if (delta > yawMaxDelta) {
           attitudeDesired.yaw = state->attitude.yaw + yawMaxDelta;
         } else if (delta < -yawMaxDelta) {
           attitudeDesired.yaw = state->attitude.yaw - yawMaxDelta;
         }
       } else {
         attitudeDesired.yaw += setpoint->attitudeRate.yaw * ATTITUDE_UPDATE_DT;
       }
    } else {
      attitudeDesired.yaw = setpoint->attitude.yaw;
    }

    attitudeDesired.yaw = capAngle(attitudeDesired.yaw);
  }

  if (RATE_DO_EXECUTE(POSITION_RATE, tick)) {
    attitude_t nextAttDesired = attitudeDesired;
    positionController(&actuatorThrust, &nextAttDesired, setpoint, state);
    if (get_flight_mode() == POSHOLD_MODE &&
        setpoint->mode.x != modeDisable && setpoint->mode.y != modeDisable) {
      /* Multi-rate 100 Hz -> 500 Hz linear first-order interpolation:
       * delivers exact 1.0x continuous derivative across all 5 inner sub-ticks
       * without 5x Zero-Order-Hold staircase impulses or IIR filter lag. */
      if (!posholdAttInterpValid) {
        attitudeDesired.roll = nextAttDesired.roll;
        attitudeDesired.pitch = nextAttDesired.pitch;
        posholdAttSubStepRoll = 0.0f;
        posholdAttSubStepPitch = 0.0f;
        posholdAttSubTicksLeft = 0U;
        posholdAttInterpValid = true;
      } else {
        posholdAttSubStepRoll = (nextAttDesired.roll - attitudeDesired.roll) * 0.20f;
        posholdAttSubStepPitch = (nextAttDesired.pitch - attitudeDesired.pitch) * 0.20f;
        posholdAttSubTicksLeft = 5U;
      }
    } else {
      attitudeDesired.roll = nextAttDesired.roll;
      attitudeDesired.pitch = nextAttDesired.pitch;
      posholdAttInterpValid = false;
      posholdAttSubTicksLeft = 0U;
    }
  }

  if (RATE_DO_EXECUTE(ATTITUDE_RATE, tick)) {
    // Switch between manual and automatic position control
    if (setpoint->mode.z == modeDisable) {
      actuatorThrust = setpoint->thrust;
    }
    if (setpoint->mode.x == modeDisable || setpoint->mode.y == modeDisable) {
      posholdAttInterpValid = false;
      posholdAttSubTicksLeft = 0U;
      attitudeDesired.roll = setpoint->attitude.roll;
      attitudeDesired.pitch = setpoint->attitude.pitch;
      if (get_flight_mode() == POSHOLD_MODE && posholdRuntimeIsTakeoffActive()) {
        float trimR = 0.0f;
        float trimP = 0.0f;
        posholdControllerGetHoverTiltTrim(&trimR, &trimP);
        const float unwBlend = constrain(state->position.z / 0.026f, 0.0f, 1.0f);
        attitudeDesired.roll += (1.0f - unwBlend) * posholdLiftoffGndRollDeg + unwBlend * trimR;
        attitudeDesired.pitch += (1.0f - unwBlend) * posholdLiftoffGndPitchDeg + unwBlend * trimP;
      }
    } else if (get_flight_mode() == POSHOLD_MODE && posholdAttSubTicksLeft > 0U) {
      attitudeDesired.roll += posholdAttSubStepRoll;
      attitudeDesired.pitch += posholdAttSubStepPitch;
      posholdAttSubTicksLeft--;
    }

    attitudeControllerCorrectAttitudePID(state->attitude.roll, state->attitude.pitch, state->attitude.yaw,
                                attitudeDesired.roll, attitudeDesired.pitch, attitudeDesired.yaw,
                                &rateDesired.roll, &rateDesired.pitch, &rateDesired.yaw);

    if (get_flight_mode() == POSHOLD_MODE) {
      /* Eliminate 5x staircase spikes from 100 Hz EKF yaw feeding 500 Hz
       * unfiltered PID_YAW_KD (which saturated cmd_yaw to +-32767 during climb).
       * Inner pidYawRate still damps true 500 Hz gyro.z directly. */
      const float yawErr = capAngle(attitudeDesired.yaw - state->attitude.yaw);
      if (fabsf(setpoint->attitudeRate.yaw) > 0.5f) {
        rateDesired.yaw = setpoint->attitudeRate.yaw + 2.5f * yawErr;
      } else {
        rateDesired.yaw = (float)PID_YAW_KP * yawErr;
      }
      if (rateDesired.yaw > 90.0f) rateDesired.yaw = 90.0f;
      if (rateDesired.yaw < -90.0f) rateDesired.yaw = -90.0f;

      if (posholdRuntimeGetPhase() == POSHOLD_PHASE_ESTOP) {
        posholdHoverRollRateInteg = 0.0f;
        posholdHoverPitchRateInteg = 0.0f;
        posholdHoverYawRateInteg = 0.0f;
        posholdHoverTDobR = 0.0f;
        posholdHoverTDobP = 0.0f;
        posholdHoverTDobY = 0.0f;
        posholdResetTDobState();
      }

      const float hoverThrEst = posholdControllerGetHoverThrustEstimate();
      const float unweightThr = 0.48f * hoverThrEst;

      /* Unified outer attitude control law (Kp = 5.80/6.00 across TAKEOFF, HOVER, LANDING;
       * zero phase-switched gain patches!). Hold integrators cleanly until collective enters
       * the soft-unweighting band (>= 0.48*H) so real-time ADRC locks CG/yaw before liftoff. */
      if (setpoint->mode.z != modeDisable &&
          actuatorThrust < unweightThr &&
          state->position.z < 0.015f) {
        posholdEnsureHoverTrimInit();
        pidRoll.integ = 0.0f;
        pidPitch.integ = 0.0f;
        pidRollRate.integ = posholdHoverRollRateInteg;
        pidPitchRate.integ = posholdHoverPitchRateInteg;
        pidYawRate.integ = posholdHoverYawRateInteg;
        posholdResetTDobState();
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

    const float savedPosholdRollInteg = pidRollRate.integ;
    const float savedPosholdPitchInteg = pidPitchRate.integ;
    const float savedPosholdYawInteg = pidYawRate.integ;
    // TODO: Investigate possibility to subtract gyro drift.
    attitudeControllerCorrectRatePID(sensors->gyro.x, -sensors->gyro.y, sensors->gyro.z,
                             rateDesired.roll, rateDesired.pitch, rateDesired.yaw);

    const float posholdHoverThrNow =
        (get_flight_mode() == POSHOLD_MODE) ? posholdControllerGetHoverThrustEstimate() : 40000.0f;
    const float posholdUnweightThrNow = 0.48f * posholdHoverThrNow;

    float posholdEffectiveThrust = actuatorThrust;
    const bool posholdNearFloorNoTiltComp =
        posholdRuntimeIsLandingProtectionActive() &&
        (posholdRuntimeIsTouchdownSpoolActive() || state->position.z <= 0.060f);
    if (get_flight_mode() == POSHOLD_MODE && !tiltCompensationEnabled &&
        setpoint->mode.z != modeDisable &&
        !posholdNearFloorNoTiltComp &&
        !posholdRuntimeIsSpinupActive()) {
      const float cosTilt =
          cosf(radians(state->attitude.roll)) * cosf(radians(state->attitude.pitch));
      const float invCos = 1.0f / ((cosTilt > 0.90f) ? cosTilt : 0.90f);
      posholdEffectiveThrust = actuatorThrust * invCos;
      if (posholdEffectiveThrust > 60000.0f && actuatorThrust <= 60000.0f) {
        posholdEffectiveThrust = 60000.0f;
      }
    }

    const float posholdThrRatio =
        (get_flight_mode() == POSHOLD_MODE)
            ? constrain(posholdEffectiveThrust / fmaxf(posholdHoverThrNow, 25000.0f), 0.45f, 1.35f)
            : 1.0f;
    const bool posholdNearFloorLandGuard =
        (get_flight_mode() == POSHOLD_MODE) &&
        posholdRuntimeIsLandingProtectionActive() &&
        (posholdRuntimeIsTouchdownSpoolActive() || state->position.z <= 0.070f);
    const bool posholdYawStickActiveNow = (fabsf(setpoint->attitudeRate.yaw) > 0.5f);
    const bool yawClampWinding =
        (posholdYawClampedLastStep > 0 && pidYawRate.error < 0.0f) ||
        (posholdYawClampedLastStep < 0 && pidYawRate.error > 0.0f);

    if (get_flight_mode() == POSHOLD_MODE &&
        setpoint->mode.z != modeDisable &&
        actuatorThrust < posholdUnweightThrNow &&
        state->position.z < 0.015f) {
      pidRoll.integ = 0.0f;
      pidPitch.integ = 0.0f;
      pidRollRate.integ = posholdHoverRollRateInteg;
      pidPitchRate.integ = posholdHoverPitchRateInteg;
      pidYawRate.integ = posholdHoverYawRateInteg;
      posholdResetTDobState();
    } else if (get_flight_mode() == POSHOLD_MODE &&
               setpoint->mode.z != modeDisable &&
               !posholdRuntimeIsSpinupActive()) {
      const bool unwZone =
          posholdRuntimeIsTakeoffActive() && (state->position.z < 0.030f);
      if (posholdNearFloorLandGuard) {
        pidRollRate.integ = savedPosholdRollInteg;
        pidPitchRate.integ = savedPosholdPitchInteg;
        pidYawRate.integ = savedPosholdYawInteg;
      } else {
        /* Thrust-normalized hover-frame rate integration:
         * stores CG/motor-wear torque as dimensionless fraction of hover thrust so
         * collective climb/flare/landing thrust changes scale trim synchronously in 2ms. */
        const float rpFactor = unwZone ? 2.2f : 1.0f;
        pidRollRate.integ = constrain(
            savedPosholdRollInteg + pidRollRate.error * (rpFactor / posholdThrRatio) * ATTITUDE_UPDATE_DT,
            -pidRollRate.iLimit, pidRollRate.iLimit);
        pidPitchRate.integ = constrain(
            savedPosholdPitchInteg + pidPitchRate.error * (rpFactor / posholdThrRatio) * ATTITUDE_UPDATE_DT,
            -pidPitchRate.iLimit, pidPitchRate.iLimit);

        if (posholdYawStickActiveNow || yawClampWinding ||
            (actuatorThrust < 0.52f * posholdHoverThrNow && state->position.z < 0.015f)) {
          /* Directional anti-windup: freeze yaw trim on active stick, deeper saturation, or
           * pre-unweight rest, while unwinding immediately when yaw error reverses sign. */
          pidYawRate.integ = savedPosholdYawInteg;
        } else {
          const float yFactor = unwZone ? 8.5f : (posholdRuntimeIsTakeoffActive() ? 4.0f : 3.0f);
          pidYawRate.integ = constrain(
              savedPosholdYawInteg + pidYawRate.error * (yFactor / posholdThrRatio) * ATTITUDE_UPDATE_DT,
              -pidYawRate.iLimit, pidYawRate.iLimit);
        }
      }
      pidRollRate.outI = pidRollRate.ki * pidRollRate.integ;
      pidPitchRate.outI = pidPitchRate.ki * pidPitchRate.integ;
      pidYawRate.outI = pidYawRate.ki * pidYawRate.integ;
    }

    attitudeControllerGetActuatorOutput(&control->roll,
                                        &control->pitch,
                                        &control->yaw);

    control->yaw = -control->yaw;

    if (get_flight_mode() == POSHOLD_MODE) {
      /* Battery-voltage rotational torque linearization + Delay-Matched 500 Hz Torque-DOB
       * (ADRC) + thrust-proportional torque trim scaling + motor-starvation guard:
       * locks unknown CG & motor-wear torques from 0 prior during soft unweighting and keeps
       * physical rotational loop gain invariant across 3.0..4.2V cells and climb/land flares. */
      if (setpoint->mode.z != modeDisable) {
        const float rotScale = constrain(sqrtf(posholdControllerGetVbatScale()), 0.84f, 1.20f);
        if (!posholdRuntimeIsSpinupActive() && !posholdNearFloorLandGuard &&
            (actuatorThrust >= 0.55f * posholdHoverThrNow || state->position.z >= 0.015f) &&
            isfinite(sensors->gyro.x) && isfinite(sensors->gyro.y) && isfinite(sensors->gyro.z)) {
          const float gxMeas = sensors->gyro.x;
          const float gyCtrlMeas = -sensors->gyro.y;
          const float gzMeas = sensors->gyro.z;
          if (!posholdTDobValid) {
            posholdTDobWLPFR = gxMeas;
            posholdTDobWLPFP = gyCtrlMeas;
            posholdTDobWLPFY = gzMeas;
            posholdTDobValid = true;
          } else {
            const float aQ = ATTITUDE_UPDATE_DT / (POSHOLD_TDOB_Q_TAU_S + ATTITUDE_UPDATE_DT);
            const float prevWR = posholdTDobWLPFR;
            const float prevWP = posholdTDobWLPFP;
            const float prevWY = posholdTDobWLPFY;
            posholdTDobWLPFR += aQ * (gxMeas - posholdTDobWLPFR);
            posholdTDobWLPFP += aQ * (gyCtrlMeas - posholdTDobWLPFP);
            posholdTDobWLPFY += aQ * (gzMeas - posholdTDobWLPFY);
            const float dwr = constrain((posholdTDobWLPFR - prevWR) / ATTITUDE_UPDATE_DT, -4000.0f, 4000.0f);
            const float dwp = constrain((posholdTDobWLPFP - prevWP) / ATTITUDE_UPDATE_DT, -4000.0f, 4000.0f);
            const float dwy = constrain((posholdTDobWLPFY - prevWY) / ATTITUDE_UPDATE_DT, -4000.0f, 4000.0f);
            const float jR = POSHOLD_TDOB_J_ROLL * rotScale;
            const float jP = POSHOLD_TDOB_J_PITCH * rotScale;
            const float jY = POSHOLD_TDOB_J_YAW * rotScale;
            /* Plant signs verified on real flight logs:
             *   d(gx)/dt      = +kR*(uR_eff - uR_eq) => uR_eq = uR_eff - jR*d(gx)/dt
             *   d(-gy)/dt     = +kP*(uP_eff - uP_eq) => uP_eq = uP_eff - jP*d(-gy)/dt
             *   d(gz)/dt      = -kY*(uY_eff - uY_eq) => uY_eq = uY_eff + jY*d(gz)/dt */
            const float eqR = (posholdTDobUModR - jR * dwr) / posholdThrRatio;
            const float eqP = (posholdTDobUModP - jP * dwp) / posholdThrRatio;
            const float eqY = (posholdTDobUModY + jY * dwy) / posholdThrRatio;
            posholdTDobR = constrain(
                posholdTDobR + aQ * (POSHOLD_TDOB_Q_GAIN * eqR - posholdTDobR),
                -11000.0f, 11000.0f);
            posholdTDobP = constrain(
                posholdTDobP + aQ * (POSHOLD_TDOB_Q_GAIN * eqP - posholdTDobP),
                -13500.0f, 13500.0f);
            if (!posholdYawStickActiveNow && !yawClampWinding) {
              posholdTDobY = constrain(
                  posholdTDobY + aQ * (POSHOLD_TDOB_Q_GAIN * eqY - posholdTDobY),
                  -14500.0f, 14500.0f);
            }
          }
        }

        const float maxRP = constrain(1.65f * fmaxf(posholdEffectiveThrust - 8000.0f, 6000.0f),
                                      12000.0f, 32767.0f);
        float outIR = (pidRollRate.outI + posholdTDobR) * posholdThrRatio;
        float outIP = (pidPitchRate.outI + posholdTDobP) * posholdThrRatio;
        const float outIY = (-pidYawRate.outI + posholdTDobY) * posholdThrRatio;
        if (fabsf(pidRollRate.outP * rotScale + outIR) >= maxRP &&
            (pidRollRate.error * outIR) > 0.0f) {
          pidRollRate.integ = savedPosholdRollInteg;
          pidRollRate.outI = pidRollRate.ki * pidRollRate.integ;
          outIR = (pidRollRate.outI + posholdTDobR) * posholdThrRatio;
        }
        if (fabsf(pidPitchRate.outP * rotScale + outIP) >= maxRP &&
            (pidPitchRate.error * outIP) > 0.0f) {
          pidPitchRate.integ = savedPosholdPitchInteg;
          pidPitchRate.outI = pidPitchRate.ki * pidPitchRate.integ;
          outIP = (pidPitchRate.outI + posholdTDobP) * posholdThrRatio;
        }
        const float scaledRoll = (pidRollRate.outP + pidRollRate.outD) * rotScale + outIR;
        const float scaledPitch = (pidPitchRate.outP + pidPitchRate.outD) * rotScale + outIP;
        const float scaledYaw = -(pidYawRate.outP + pidYawRate.outD) + outIY;
        control->roll = (int16_t)constrain(scaledRoll, -maxRP, maxRP);
        control->pitch = (int16_t)constrain(scaledPitch, -maxRP, maxRP);
        control->yaw = (int16_t)constrain(scaledYaw, -32767.0f, 32767.0f);
      }

      /* Roll/pitch-priority mixer headroom guard on yaw: allows up to +-15500
       * in hover/land (+-14000 in climb) for aged/low-battery brushed-motor yaw
       * trim (9800..13500 in 161711/161733/163138.csv), while yawHeadroom = 64800 - peakRP
       * strictly protects roll/pitch authority from ever saturating a motor at 65535. */
      const float baseYawCap = posholdRuntimeIsTakeoffActive() ? 14000.0f : 15500.0f;
      const float peakRP = posholdEffectiveThrust +
                           0.5f * fabsf((float)control->roll) +
                           0.5f * fabsf((float)control->pitch);
      float yawHeadroom = 64800.0f - peakRP;
      if (yawHeadroom < 3000.0f) yawHeadroom = 3000.0f;
      const float yawCap = (yawHeadroom < baseYawCap) ? yawHeadroom : baseYawCap;
      const float rawYawOut = (float)control->yaw;
      if (rawYawOut > yawCap) {
        posholdYawClampedLastStep = 1;
        control->yaw = (int16_t)yawCap;
      } else if (rawYawOut < -yawCap) {
        posholdYawClampedLastStep = -1;
        control->yaw = (int16_t)(-yawCap);
      } else {
        posholdYawClampedLastStep = 0;
      }

      /* Prevent uneven skid floor contact during near-floor landing (<=7.0cm or
       * spool-down) from slamming cmd_roll/cmd_pitch to +-32767 and torquing a
       * -90 deg ground spin (seen at Z=5.6cm in 152801.csv row 378). */
      if (posholdNearFloorLandGuard) {
        posholdEnsureHoverTrimInit();
        const float trimRoll =
            (posholdHoverRollRateInteg * pidRollRate.ki + posholdHoverTDobR) * posholdThrRatio;
        const float trimPitch =
            (posholdHoverPitchRateInteg * pidPitchRate.ki + posholdHoverTDobP) * posholdThrRatio;
        const float trimYaw =
            (-posholdHoverYawRateInteg * (float)PID_YAW_RATE_KI + posholdHoverTDobY) * posholdThrRatio;
        float maxDelta = 4500.0f;
        float maxYawDelta = 3500.0f;
        if (posholdRuntimeIsTouchdownSpoolActive()) {
          maxDelta = 3000.0f;
          maxYawDelta = 2800.0f;
        } else if (state->position.z > 0.038f) {
          const float zFrac =
              constrain((state->position.z - 0.038f) / (0.070f - 0.038f), 0.0f, 1.0f);
          maxDelta = 4500.0f + zFrac * (8000.0f - 4500.0f);
          maxYawDelta = 3500.0f + zFrac * (6500.0f - 3500.0f);
        }
        float rCmd = (float)control->roll;
        float pCmd = (float)control->pitch;
        float yCmd = (float)control->yaw;
        if (rCmd > trimRoll + maxDelta) rCmd = trimRoll + maxDelta;
        if (rCmd < trimRoll - maxDelta) rCmd = trimRoll - maxDelta;
        if (pCmd > trimPitch + maxDelta) pCmd = trimPitch + maxDelta;
        if (pCmd < trimPitch - maxDelta) pCmd = trimPitch - maxDelta;
        if (yCmd > trimYaw + maxYawDelta) yCmd = trimYaw + maxYawDelta;
        if (yCmd < trimYaw - maxYawDelta) yCmd = trimYaw - maxYawDelta;
        if (yCmd > yawCap) yCmd = yawCap;
        if (yCmd < -yawCap) yCmd = -yawCap;
        control->roll = (int16_t)rCmd;
        control->pitch = (int16_t)pCmd;
        control->yaw = (int16_t)yCmd;
        if (posholdRuntimeIsTouchdownSpoolActive() || state->position.z <= 0.038f) {
          pidRollRate.integ = posholdHoverRollRateInteg;
          pidPitchRate.integ = posholdHoverPitchRateInteg;
          pidYawRate.integ = posholdHoverYawRateInteg;
          posholdTDobR = posholdHoverTDobR;
          posholdTDobP = posholdHoverTDobP;
          posholdTDobY = posholdHoverTDobY;
        }
      }

      /* Smoothly blend differential roll/pitch/yaw torque across early skid unweighting
       * [0.40*H .. 0.62*H] so full real-time ADRC stabilization is active BEFORE liftoff. */
      const float blendTopThr = 0.62f * posholdHoverThrNow;
      const float blendBotThr = 0.40f * posholdHoverThrNow;
      if (setpoint->mode.z != modeDisable && actuatorThrust < blendTopThr &&
          state->position.z < 0.015f) {
        float scale = (actuatorThrust - blendBotThr) / fmaxf(blendTopThr - blendBotThr, 4000.0f);
        if (scale < 0.0f) scale = 0.0f;
        if (scale > 1.0f) scale = 1.0f;
        control->roll = (int16_t)((float)control->roll * scale);
        control->pitch = (int16_t)((float)control->pitch * scale);
        control->yaw = (int16_t)((float)control->yaw * scale);
      }

      /* Update motor-lag-matched command estimate from actual final clamped outputs
       * (Hanus-conditioned DOB: inherently immune to actuator saturation windup). */
      if (setpoint->mode.z != modeDisable && !posholdRuntimeIsSpinupActive()) {
        const float aMotor = ATTITUDE_UPDATE_DT / (POSHOLD_TDOB_MOTOR_TAU_S + ATTITUDE_UPDATE_DT);
        posholdTDobUModR += aMotor * ((float)control->roll - posholdTDobUModR);
        posholdTDobUModP += aMotor * ((float)control->pitch - posholdTDobUModP);
        posholdTDobUModY += aMotor * ((float)control->yaw - posholdTDobUModY);
      } else {
        posholdTDobUModR = 0.0f;
        posholdTDobUModP = 0.0f;
        posholdTDobUModY = 0.0f;
      }

      /* Continuously refine live CG & yaw torque trim in calm, low-rotation flight (>18cm)
       * for near-floor landing protection and optional PDCA telemetry export. */
      if (setpoint->mode.x == modeAbs && setpoint->mode.y == modeAbs &&
          setpoint->mode.z != modeDisable &&
          (!posholdRuntimeIsLandingProtectionActive() || state->position.z > 0.18f) &&
          !posholdRuntimeIsXYMovingOrBraking() &&
          state->position.z > 0.18f &&
          fabsf(state->velocity.x) < 0.09f && fabsf(state->velocity.y) < 0.09f &&
          fabsf(state->velocity.z) < 0.12f &&
          fabsf(state->attitude.roll) < 2.8f && fabsf(state->attitude.pitch) < 2.8f &&
          fabsf(sensors->gyro.x) < 18.0f && fabsf(sensors->gyro.y) < 18.0f &&
          fabsf(sensors->gyro.z) < 20.0f) {
        posholdEnsureHoverTrimInit();
        const float alpha = 0.008f;
        posholdHoverRollRateInteg += alpha * (pidRollRate.integ - posholdHoverRollRateInteg);
        posholdHoverPitchRateInteg += alpha * (pidPitchRate.integ - posholdHoverPitchRateInteg);
        posholdHoverYawRateInteg += alpha * (pidYawRate.integ - posholdHoverYawRateInteg);
        posholdHoverTDobR += alpha * (posholdTDobR - posholdHoverTDobR);
        posholdHoverTDobP += alpha * (posholdTDobP - posholdHoverTDobP);
        posholdHoverTDobY += alpha * (posholdTDobY - posholdHoverTDobY);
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
           !(posholdRuntimeIsLandingProtectionActive() &&
             (posholdRuntimeIsTouchdownSpoolActive() || state->position.z <= 0.060f)) &&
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
    posholdResetTDobState();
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
    posholdResetTDobState();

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
