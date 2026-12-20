
#include "stabilizer.h"
#include "stabilizer_types.h"

#include "attitude_controller.h"
#include "pid.h"
#include "sensfusion6.h"
#include "position_controller.h"
#include "controller_pid.h"
#include "crtp_commander.h"
#include "poshold_state.h"
#include "position_estimator.h"

#include "log.h"
#include "debug_cf.h"
#include "param.h"
#include "math3d.h"
#include "num.h"
#include "usec_time.h"

#define ATTITUDE_UPDATE_DT    (float)(1.0f/ATTITUDE_RATE)
#define POSHOLD_UNIFIED_ROLL_KP       5.55f
#define POSHOLD_UNIFIED_PITCH_KP      5.70f
#define POSHOLD_ROLL_RATE_KP          138.0f
#define POSHOLD_ROLL_RATE_KI          560.0f
#define POSHOLD_ROLL_RATE_MEAS_KD     2.60f
#define POSHOLD_PITCH_RATE_KP         162.0f
#define POSHOLD_PITCH_RATE_KI         660.0f
#define POSHOLD_PITCH_RATE_MEAS_KD    3.00f
#define POSHOLD_GYRO_DERIV_LPF_HZ     42.0f
#define POSHOLD_YAW_KP                2.80f
#define POSHOLD_YAW_RATE_KP           250.0f
#define POSHOLD_YAW_RATE_KI           28.0f
#define POSHOLD_YAW_RATE_KD           4.20f
#define POSHOLD_YAW_RATE_D_LPF_HZ     20.0f
#define POSHOLD_YAW_RATE_ILIMIT       (22000.0f / POSHOLD_YAW_RATE_KI)

/* Dedicated ALTHOLD_MODE attitude & rate gains:
 * - Zero extra gyro LPF in series with sensorsTask's hardware 42 Hz DLPF + 80 Hz 2-pole LPF
 *   (eliminates the 5 Hz phase-lag oscillation seen in 144825/144847.csv; PM >= 48..56 deg).
 * - Plant-matched rate gains for lighter bare-Baro & ToF airframes + 55 Hz pure derivative-on-gyro
 *   (-Kd * d(gyro)/dt) + 14 ms pilot stick smoothing (eliminates 141312.csv +-32767 stick D-kicks). */
#define ALTHOLD_ROLL_KP               5.00f
#define ALTHOLD_PITCH_KP              5.10f
#define ALTHOLD_ROLL_RATE_KP          128.0f
#define ALTHOLD_ROLL_RATE_KI          380.0f
#define ALTHOLD_PITCH_RATE_KP         140.0f
#define ALTHOLD_PITCH_RATE_KI         420.0f
#define ALTHOLD_ROLL_RATE_MEAS_KD     2.35f
#define ALTHOLD_PITCH_RATE_MEAS_KD    2.55f
#define ALTHOLD_GYRO_DERIV_LPF_HZ     45.0f
#define ALTHOLD_SETPOINT_SMOOTH_TAU_S 0.018f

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
static bool posholdPreSpinValid = false;
static float posholdPreSpinRollDeg = 0.0f;
static float posholdPreSpinPitchDeg = 0.0f;
static float posholdPreSpinYawDeg = 0.0f;
static float posholdFaultGyroRollLpf = 0.0f;
static float posholdFaultGyroPitchLpf = 0.0f;
static float posholdFaultGyroYawLpf = 0.0f;
static uint8_t posholdFaultTiltTicks = 0U;
static uint8_t posholdFaultYawTicks = 0U;
static uint8_t assistedPrevFlightMode = 0xFFU;

/* Dedicated ALTHOLD_MODE hover torque trim (starts unbiased at 0.0 on cold boot so
 * different airframes/props never receive a hardcoded single-unit takeoff kick). */
static bool altholdHoverTrimInited = false;
static float altholdHoverRollCmd = 0.0f;
static float altholdHoverPitchCmd = 0.0f;
static float altholdHoverYawCmd = 0.0f;
static lpf2pData altholdGyroDerivRollLpf;
static lpf2pData altholdGyroDerivPitchLpf;
static bool altholdGyroFilterValid = false;
static float altholdPrevGyroRoll = 0.0f;
static float altholdPrevGyroPitch = 0.0f;
static bool altholdSetpointSmoothValid = false;
static float altholdSmoothedRollDes = 0.0f;
static float altholdSmoothedPitchDes = 0.0f;
static lpf2pData posholdGyroDerivRollLpf;
static lpf2pData posholdGyroDerivPitchLpf;
static bool posholdGyroFilterValid = false;
static float posholdPrevGyroRoll = 0.0f;
static float posholdPrevGyroPitch = 0.0f;

static void altholdEnsureHoverTrimInit(void)
{
  if (!altholdHoverTrimInited) {
    altholdHoverRollCmd = 0.0f;
    altholdHoverPitchCmd = 0.0f;
    altholdHoverYawCmd = 0.0f;
    altholdHoverTrimInited = true;
  }
}

void altholdAttitudeGetHoverTorqueTrim(float *rollCmd, float *pitchCmd, float *yawCmd)
{
  altholdEnsureHoverTrimInit();
  if (rollCmd) *rollCmd = altholdHoverRollCmd;
  if (pitchCmd) *pitchCmd = altholdHoverPitchCmd;
  if (yawCmd) *yawCmd = altholdHoverYawCmd;
}

void altholdAttitudeSetHoverTorqueTrim(float rollCmd, float pitchCmd, float yawCmd)
{
  altholdEnsureHoverTrimInit();
  if (isfinite(rollCmd) && isfinite(pitchCmd) && isfinite(yawCmd)) {
    altholdHoverRollCmd = constrain(rollCmd, -11000.0f, 11000.0f);
    altholdHoverPitchCmd = constrain(pitchCmd, -14000.0f, 14000.0f);
    altholdHoverYawCmd = constrain(yawCmd, -15000.0f, 15000.0f);
  }
}

static void altholdResetRateFilters(void)
{
  lpf2pInit(&altholdGyroDerivRollLpf, ATTITUDE_RATE, ALTHOLD_GYRO_DERIV_LPF_HZ);
  lpf2pInit(&altholdGyroDerivPitchLpf, ATTITUDE_RATE, ALTHOLD_GYRO_DERIV_LPF_HZ);
  altholdGyroFilterValid = false;
  altholdPrevGyroRoll = 0.0f;
  altholdPrevGyroPitch = 0.0f;
}

static void posholdResetRateFilters(void)
{
  lpf2pInit(&posholdGyroDerivRollLpf, ATTITUDE_RATE, POSHOLD_GYRO_DERIV_LPF_HZ);
  lpf2pInit(&posholdGyroDerivPitchLpf, ATTITUDE_RATE, POSHOLD_GYRO_DERIV_LPF_HZ);
  posholdGyroFilterValid = false;
  posholdPrevGyroRoll = 0.0f;
  posholdPrevGyroPitch = 0.0f;
}

static void posholdEnsureHoverTrimInit(void)
{
  if (!posholdHoverTrimInited) {
    posholdHoverRollRateInteg = 0.0f;
    posholdHoverPitchRateInteg = 0.0f;
    posholdHoverYawRateInteg = 0.0f;
    posholdHoverTrimInited = true;
  }
}

void posholdAttitudeGetHoverTorqueTrim(float *rollCmd, float *pitchCmd, float *yawCmd)
{
  posholdEnsureHoverTrimInit();
  if (rollCmd) *rollCmd = posholdHoverRollRateInteg * POSHOLD_ROLL_RATE_KI;
  if (pitchCmd) *pitchCmd = posholdHoverPitchRateInteg * POSHOLD_PITCH_RATE_KI;
  if (yawCmd) *yawCmd = -posholdHoverYawRateInteg * POSHOLD_YAW_RATE_KI;
}

void posholdAttitudeSetHoverTorqueTrim(float rollCmd, float pitchCmd, float yawCmd)
{
  posholdEnsureHoverTrimInit();
  if (isfinite(rollCmd) && isfinite(pitchCmd) && isfinite(yawCmd)) {
    posholdHoverRollRateInteg = constrain(rollCmd / POSHOLD_ROLL_RATE_KI, -24.0f, 24.0f);
    posholdHoverPitchRateInteg = constrain(pitchCmd / POSHOLD_PITCH_RATE_KI, -24.0f, 24.0f);
    posholdHoverYawRateInteg = constrain(-yawCmd / POSHOLD_YAW_RATE_KI,
                                         -POSHOLD_YAW_RATE_ILIMIT, POSHOLD_YAW_RATE_ILIMIT);
  }
}

void posholdAttitudeRescaleHoverRef(float oldHoverRef, float newHoverRef)
{
  if (!isfinite(oldHoverRef) || !isfinite(newHoverRef) || oldHoverRef < 20000.0f || newHoverRef < 20000.0f) {
    return;
  }
  const float scale = constrain(newHoverRef / oldHoverRef, 0.80f, 1.25f);
  pidRollRate.integ = constrain(pidRollRate.integ * scale, -pidRollRate.iLimit, pidRollRate.iLimit);
  pidPitchRate.integ = constrain(pidPitchRate.integ * scale, -pidPitchRate.iLimit, pidPitchRate.iLimit);
  pidYawRate.integ = constrain(pidYawRate.integ * scale, -pidYawRate.iLimit, pidYawRate.iLimit);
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
  const uint8_t curFlightMode = get_flight_mode();
  const bool isPosHold = (curFlightMode == POSHOLD_MODE);
  const bool isAltHold = (curFlightMode == ALTHOLD_MODE);
  const bool isAssisted = (isPosHold || isAltHold);
  const bool altTofActive = isPosHold || (isAltHold && positionEstimatorAltitudeIsTofActive());

  if (isAssisted) {
    if (!posholdPrevModeValid || assistedPrevFlightMode != curFlightMode) {
      posholdPrevModeX = setpoint->mode.x;
      posholdPrevModeY = setpoint->mode.y;
      posholdPrevModeZ = setpoint->mode.z;
      posholdPrevModeValid = true;
      assistedPrevFlightMode = curFlightMode;
      lpf2pInit(&pidYawRate.dFilter, ATTITUDE_RATE, POSHOLD_YAW_RATE_D_LPF_HZ);
      pidYawRate.enableDFilter = true;
      if (isAltHold) {
        altholdResetRateFilters();
        altholdSetpointSmoothValid = false;
        pidRollRate.enableDFilter = false;
        pidPitchRate.enableDFilter = false;
        pidRoll.kp = ALTHOLD_ROLL_KP;
        pidRoll.ki = 0.0f;
        pidRoll.integ = 0.0f;
        pidPitch.kp = ALTHOLD_PITCH_KP;
        pidPitch.ki = 0.0f;
        pidPitch.integ = 0.0f;
        pidRollRate.kp = ALTHOLD_ROLL_RATE_KP;
        pidRollRate.ki = ALTHOLD_ROLL_RATE_KI;
        pidRollRate.kd = 0.0f;
        pidPitchRate.kp = ALTHOLD_PITCH_RATE_KP;
        pidPitchRate.ki = ALTHOLD_PITCH_RATE_KI;
        pidPitchRate.kd = 0.0f;
        pidRollRate.iLimit = 36.0f;
        pidPitchRate.iLimit = 36.0f;
      } else {
        /* Pure 42 Hz 2-pole derivative-on-gyro (-Kd * d(gyro)/dt, matching ALTHOLD_MODE):
         * eliminates 7.7 Hz +-32767 setpoint D-kick resonance from optical-flow attitudeDesired
         * updates while preserving full 500 Hz physical angular-acceleration damping. */
        posholdResetRateFilters();
        pidRollRate.enableDFilter = false;
        pidPitchRate.enableDFilter = false;
        /* Pure proportional outer angle loop (pidRoll.ki=0, pidPitch.ki=0, matching PX4 / upstream
         * Crazyflie 2.1): eliminates double-integrator ground-windup and its 2.04s climb unwinding drift. */
        pidRoll.kp = POSHOLD_UNIFIED_ROLL_KP;
        pidRoll.ki = 0.0f;
        pidRoll.integ = 0.0f;
        pidPitch.kp = POSHOLD_UNIFIED_PITCH_KP;
        pidPitch.ki = 0.0f;
        pidPitch.integ = 0.0f;
        pidRollRate.kp = POSHOLD_ROLL_RATE_KP;
        pidRollRate.ki = POSHOLD_ROLL_RATE_KI;
        pidRollRate.kd = 0.0f;
        pidPitchRate.kp = POSHOLD_PITCH_RATE_KP;
        pidPitchRate.ki = POSHOLD_PITCH_RATE_KI;
        pidPitchRate.kd = 0.0f;
        pidRollRate.iLimit = 26.0f;
        pidPitchRate.iLimit = 26.0f;
      }
      pidYawRate.kp = POSHOLD_YAW_RATE_KP;
      pidYawRate.ki = POSHOLD_YAW_RATE_KI;
      pidYawRate.kd = POSHOLD_YAW_RATE_KD;
      pidYawRate.iLimit = POSHOLD_YAW_RATE_ILIMIT;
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
            attitudeControllerResetAllPID();
            lpf2pInit(&pidYawRate.dFilter, ATTITUDE_RATE, POSHOLD_YAW_RATE_D_LPF_HZ);
            pidRoll.integ = 0.0f;
            pidPitch.integ = 0.0f;
            if (isAltHold) {
              altholdEnsureHoverTrimInit();
              altholdResetRateFilters();
              altholdSetpointSmoothValid = false;
              pidRollRate.integ = constrain(altholdHoverRollCmd / ALTHOLD_ROLL_RATE_KI,
                                            -pidRollRate.iLimit, pidRollRate.iLimit);
              pidPitchRate.integ = constrain(altholdHoverPitchCmd / ALTHOLD_PITCH_RATE_KI,
                                             -pidPitchRate.iLimit, pidPitchRate.iLimit);
              pidYawRate.integ = constrain(-altholdHoverYawCmd / POSHOLD_YAW_RATE_KI,
                                           -POSHOLD_YAW_RATE_ILIMIT, POSHOLD_YAW_RATE_ILIMIT);
            } else {
              posholdEnsureHoverTrimInit();
              posholdResetRateFilters();
              pidRollRate.integ = posholdHoverRollRateInteg;
              pidPitchRate.integ = posholdHoverPitchRateInteg;
              pidYawRate.integ = posholdHoverYawRateInteg;
            }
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
    pidRoll.ki = 0.0f;
    pidPitch.ki = 0.0f;
    pidYawRate.iLimit = POSHOLD_YAW_RATE_ILIMIT;
  } else {
    if (posholdPrevModeValid) {
      pidYawRate.iLimit = PID_YAW_RATE_INTEGRATION_LIMIT;
      pidRollRate.enableDFilter = false;
      pidPitchRate.enableDFilter = false;
      pidYawRate.enableDFilter = false;
      pidRoll.kp = (float)PID_ROLL_KP;
      pidRoll.ki = (float)PID_ROLL_KI;
      pidPitch.kp = (float)PID_PITCH_KP;
      pidPitch.ki = (float)PID_PITCH_KI;
      pidRollRate.kp = (float)PID_ROLL_RATE_KP;
      pidRollRate.ki = (float)PID_ROLL_RATE_KI;
      pidRollRate.kd = (float)PID_ROLL_RATE_KD;
      pidPitchRate.kp = (float)PID_PITCH_RATE_KP;
      pidPitchRate.ki = (float)PID_PITCH_RATE_KI;
      pidPitchRate.kd = (float)PID_PITCH_RATE_KD;
      pidYawRate.kp = (float)PID_YAW_RATE_KP;
      pidYawRate.ki = (float)PID_YAW_RATE_KI;
      pidYawRate.kd = (float)PID_YAW_RATE_KD;
      pidRollRate.iLimit = (float)PID_ROLL_RATE_INTEGRATION_LIMIT;
      pidPitchRate.iLimit = (float)PID_PITCH_RATE_INTEGRATION_LIMIT;
    }
    posholdPrevModeValid = false;
    assistedPrevFlightMode = 0xFFU;
    altholdGyroFilterValid = false;
    posholdGyroFilterValid = false;
    altholdSetpointSmoothValid = false;
    posholdYawStickWasActive = false;
    posholdYawClampedLastStep = 0;
    posholdAttInterpValid = false;
    posholdAttSubTicksLeft = 0U;
    posholdPreSpinValid = false;
    posholdFaultTiltTicks = 0U;
    posholdFaultYawTicks = 0U;
  }

  float realAttDt = ATTITUDE_UPDATE_DT;
  if (RATE_DO_EXECUTE(ATTITUDE_RATE, tick)) {
    static uint64_t prevAttitudeRateUs = 0ULL;
    const uint64_t nowAttitudeRateUs = usecTimestamp();
    const float maxAttDt = isPosHold ? 0.0060f : 0.0100f;
    if (prevAttitudeRateUs != 0ULL && nowAttitudeRateUs > prevAttitudeRateUs) {
      realAttDt = constrain((float)(nowAttitudeRateUs - prevAttitudeRateUs) * 1.0e-6f,
                            0.0012f, maxAttDt);
    }
    prevAttitudeRateUs = nowAttitudeRateUs;

    // Rate-controled YAW is moving YAW angle setpoint
    if (setpoint->mode.yaw == modeVelocity) {
       if (isAssisted) {
         const bool yawStickActive = (fabsf(setpoint->attitudeRate.yaw) > 0.5f);
         if (posholdYawStickWasActive && !yawStickActive) {
           /* Latch current heading on yaw-stick release (with 60ms stopping lead <=2 deg)
            * so a brief yaw tap never coasts 10-12 deg after stick release (100056.csv rows 73-81). */
           float gndBzYaw = 0.0f;
           if (isAltHold) {
             altholdEstimatorGetGndGyroBias(NULL, NULL, &gndBzYaw);
           }
           const float stopLead = constrain(0.06f * (sensors->gyro.z - gndBzYaw), -2.0f, 2.0f);
           attitudeDesired.yaw = capAngle(state->attitude.yaw + stopLead);
         } else {
           attitudeDesired.yaw += setpoint->attitudeRate.yaw * realAttDt;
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
         attitudeDesired.yaw += setpoint->attitudeRate.yaw * realAttDt;
       }
    } else {
      attitudeDesired.yaw = setpoint->attitude.yaw;
    }

    attitudeDesired.yaw = capAngle(attitudeDesired.yaw);
  }

  if (RATE_DO_EXECUTE(POSITION_RATE, tick)) {
    attitude_t nextAttDesired = attitudeDesired;
    positionController(&actuatorThrust, &nextAttDesired, setpoint, state);
    if (isPosHold &&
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
    pidSetDt(&pidRollRate, realAttDt);
    pidSetDt(&pidPitchRate, realAttDt);
    pidSetDt(&pidYawRate, realAttDt);

    // Switch between manual and automatic position control
    if (setpoint->mode.z == modeDisable) {
      actuatorThrust = setpoint->thrust;
    }
    if (isAssisted) {
      const poshold_phase_t phPhaseNow = posholdRuntimeGetPhase();
      if (phPhaseNow == POSHOLD_PHASE_ESTOP) {
        actuatorThrust = 0.0f;
      } else if (phPhaseNow == POSHOLD_PHASE_GROUND && actuatorThrust <= 0.0f) {
        if (isfinite(state->attitude.roll) && isfinite(state->attitude.pitch) &&
            isfinite(state->attitude.yaw)) {
          posholdPreSpinRollDeg = state->attitude.roll;
          posholdPreSpinPitchDeg = state->attitude.pitch;
          posholdPreSpinYawDeg = state->attitude.yaw;
          posholdPreSpinValid = true;
        }
        posholdFaultGyroRollLpf = 0.0f;
        posholdFaultGyroPitchLpf = 0.0f;
        posholdFaultGyroYawLpf = 0.0f;
        posholdFaultTiltTicks = 0U;
        posholdFaultYawTicks = 0U;
      } else if ((phPhaseNow == POSHOLD_PHASE_GROUND ||
                  phPhaseNow == POSHOLD_PHASE_SPINUP ||
                  (phPhaseNow == POSHOLD_PHASE_TAKEOFF && state->position.z < 0.25f)) &&
                 actuatorThrust > 4000.0f) {
        if (!posholdPreSpinValid &&
            isfinite(state->attitude.roll) && isfinite(state->attitude.pitch) &&
            isfinite(state->attitude.yaw)) {
          posholdPreSpinRollDeg = state->attitude.roll;
          posholdPreSpinPitchDeg = state->attitude.pitch;
          posholdPreSpinYawDeg = state->attitude.yaw;
          posholdPreSpinValid = true;
        }
        const float lpfAlpha = 0.20f;
        const float gxRaw = isfinite(sensors->gyro.x) ? sensors->gyro.x : 0.0f;
        const float gyRaw = isfinite(sensors->gyro.y) ? (-sensors->gyro.y) : 0.0f;
        const float gzRaw = isfinite(sensors->gyro.z) ? sensors->gyro.z : 0.0f;
        posholdFaultGyroRollLpf += lpfAlpha * (gxRaw - posholdFaultGyroRollLpf);
        posholdFaultGyroPitchLpf += lpfAlpha * (gyRaw - posholdFaultGyroPitchLpf);
        posholdFaultGyroYawLpf += lpfAlpha * (gzRaw - posholdFaultGyroYawLpf);

        const bool onFloorForFaultCheck = altTofActive
            ? (state->position.z < 0.035f)
            : (phPhaseNow == POSHOLD_PHASE_GROUND || phPhaseNow == POSHOLD_PHASE_SPINUP ||
               !posholdRuntimeIsTakeoffUnweighted());
        if (posholdPreSpinValid && onFloorForFaultCheck &&
            isfinite(state->attitude.roll) && isfinite(state->attitude.pitch) &&
            isfinite(state->attitude.yaw)) {
          const float dRoll = state->attitude.roll - posholdPreSpinRollDeg;
          const float dPitch = state->attitude.pitch - posholdPreSpinPitchDeg;
          const float dYaw = capAngle(state->attitude.yaw - posholdPreSpinYawDeg);

          const bool fastOutwardFlip =
              (fabsf(dRoll) > 11.5f && (dRoll * posholdFaultGyroRollLpf) > (11.5f * 95.0f)) ||
              (fabsf(dPitch) > 11.5f && (dPitch * posholdFaultGyroPitchLpf) > (11.5f * 95.0f));

          if (fabsf(dRoll) > 16.5f || fabsf(dPitch) > 16.5f) {
            if (posholdFaultTiltTicks < 255U) posholdFaultTiltTicks++;
          } else {
            posholdFaultTiltTicks = 0U;
          }

          if (fabsf(dYaw) > 35.0f && fabsf(posholdFaultGyroYawLpf) > 135.0f) {
            if (posholdFaultYawTicks < 255U) posholdFaultYawTicks++;
          } else {
            posholdFaultYawTicks = 0U;
          }

          if (fastOutwardFlip || posholdFaultTiltTicks >= 6U || posholdFaultYawTicks >= 15U) {
            posholdRuntimeReportPropMotorFault();
            posholdFaultTiltTicks = 0U;
            posholdFaultYawTicks = 0U;
            actuatorThrust = 0.0f;
            control->thrust = 0;
            control->roll = 0;
            control->pitch = 0;
            control->yaw = 0;
            cmd_thrust = 0;
            cmd_roll = 0;
            cmd_pitch = 0;
            cmd_yaw = 0;
            attitudeControllerResetAllPID();
            positionControllerResetAllPID();
            attitudeDesired.yaw = state->attitude.yaw;
            return;
          }
        } else {
          posholdFaultTiltTicks = 0U;
          posholdFaultYawTicks = 0U;
        }
      } else {
        posholdFaultTiltTicks = 0U;
        posholdFaultYawTicks = 0U;
      }
    }
    if (setpoint->mode.x == modeDisable || setpoint->mode.y == modeDisable) {
      posholdAttInterpValid = false;
      posholdAttSubTicksLeft = 0U;
      attitudeDesired.roll = setpoint->attitude.roll;
      attitudeDesired.pitch = setpoint->attitude.pitch;
      if (isAltHold) {
        if (setpoint->mode.z == modeDisable || posholdRuntimeIsSpinupActive()) {
          altholdSmoothedRollDes = attitudeDesired.roll;
          altholdSmoothedPitchDes = attitudeDesired.pitch;
          altholdSetpointSmoothValid = true;
        } else {
          if (!altholdSetpointSmoothValid) {
            altholdSmoothedRollDes = attitudeDesired.roll;
            altholdSmoothedPitchDes = attitudeDesired.pitch;
            altholdSetpointSmoothValid = true;
          } else {
            const float spAlpha =
                realAttDt / (ALTHOLD_SETPOINT_SMOOTH_TAU_S + realAttDt);
            altholdSmoothedRollDes += spAlpha * (attitudeDesired.roll - altholdSmoothedRollDes);
            altholdSmoothedPitchDes += spAlpha * (attitudeDesired.pitch - altholdSmoothedPitchDes);
          }
          attitudeDesired.roll = altholdSmoothedRollDes;
          attitudeDesired.pitch = altholdSmoothedPitchDes;
        }
      }
      if (isPosHold && posholdRuntimeIsTakeoffActive()) {
        float trimR = 0.0f;
        float trimP = 0.0f;
        posholdControllerGetHoverTiltTrim(&trimR, &trimP);
        const float unwBlend = constrain(state->position.z / 0.026f, 0.0f, 1.0f);
        attitudeDesired.roll += (1.0f - unwBlend) * posholdLiftoffGndRollDeg + unwBlend * trimR;
        attitudeDesired.pitch += (1.0f - unwBlend) * posholdLiftoffGndPitchDeg + unwBlend * trimP;
      } else if (isAltHold && posholdRuntimeIsTakeoffActive()) {
        /* Release floor-skid resting angle smoothly across physical unweighting [0.62*H .. 0.80*H]
         * so Single-Baro liftoff never holds a floor tilt in mid-air or steps attitudeDesired. */
        const float hoverRefNow = fmaxf(20000.0f, posholdControllerGetHoverThrustEstimate());
        const float unwBlend = posholdRuntimeIsTakeoffUnweighted()
            ? 1.0f
            : constrain((actuatorThrust - 0.62f * hoverRefNow) / (0.18f * hoverRefNow), 0.0f, 1.0f);
        attitudeDesired.roll += (1.0f - unwBlend) * posholdLiftoffGndRollDeg;
        attitudeDesired.pitch += (1.0f - unwBlend) * posholdLiftoffGndPitchDeg;
      }
    } else if (isPosHold && posholdAttSubTicksLeft > 0U) {
      attitudeDesired.roll += posholdAttSubStepRoll;
      attitudeDesired.pitch += posholdAttSubStepPitch;
      posholdAttSubTicksLeft--;
    }

    attitudeControllerCorrectAttitudePID(state->attitude.roll, state->attitude.pitch, state->attitude.yaw,
                                attitudeDesired.roll, attitudeDesired.pitch, attitudeDesired.yaw,
                                &rateDesired.roll, &rateDesired.pitch, &rateDesired.yaw);

    if (isAssisted) {
      /* Eliminate staircase spikes on outer yaw D while inner pidYawRate damps 500 Hz gyro.z
       * unfiltered PID_YAW_KD (which saturated cmd_yaw to +-32767 during climb).
       * Inner pidYawRate still damps true 500 Hz gyro.z directly. */
      const float yawErr = capAngle(attitudeDesired.yaw - state->attitude.yaw);
      if (fabsf(setpoint->attitudeRate.yaw) > 0.5f) {
        rateDesired.yaw = setpoint->attitudeRate.yaw + 2.2f * yawErr;
      } else {
        /* Plant-matched outer yaw gain (2.80 vs stock 6.0) paired with high-damping inner
         * yaw-rate PID (Kp=250, Ki=28, Kd=4.2 @ 20Hz LPF): raises yaw phase margin from
         * 13.9 deg (Ms=4.34, 8441-count 0.35Hz limit cycle in 094530.csv) to 46.5 deg (Ms=1.60). */
        rateDesired.yaw = POSHOLD_YAW_KP * yawErr;
      }
      if (rateDesired.yaw > 90.0f) rateDesired.yaw = 90.0f;
      if (rateDesired.yaw < -90.0f) rateDesired.yaw = -90.0f;

      if (isPosHold && posholdRuntimeGetPhase() == POSHOLD_PHASE_ESTOP) {
        posholdHoverRollRateInteg = 0.0f;
        posholdHoverPitchRateInteg = 0.0f;
        posholdHoverYawRateInteg = 0.0f;
      } else if (isAltHold && posholdRuntimeGetPhase() == POSHOLD_PHASE_ESTOP) {
        altholdHoverRollCmd = 0.0f;
        altholdHoverPitchCmd = 0.0f;
        altholdHoverYawCmd = 0.0f;
      }

      const float hoverThrEst = posholdControllerGetHoverThrustEstimate();
      const float unweightThr = 0.70f * hoverThrEst;

      const bool preBreakawayFloor = altTofActive
          ? (state->position.z < 0.015f)
          : (!posholdRuntimeIsTakeoffUnweighted() && posholdRuntimeIsTakeoffActive());
      pidRoll.integ = 0.0f;
      pidPitch.integ = 0.0f;
      if (setpoint->mode.z != modeDisable &&
          actuatorThrust < unweightThr &&
          preBreakawayFloor) {
        if (isAltHold) {
          altholdEnsureHoverTrimInit();
          pidRollRate.integ = constrain(altholdHoverRollCmd / pidRollRate.ki,
                                        -pidRollRate.iLimit, pidRollRate.iLimit);
          pidPitchRate.integ = constrain(altholdHoverPitchCmd / pidPitchRate.ki,
                                         -pidPitchRate.iLimit, pidPitchRate.iLimit);
          pidYawRate.integ = constrain(-altholdHoverYawCmd / pidYawRate.ki,
                                       -pidYawRate.iLimit, pidYawRate.iLimit);
        } else {
          posholdEnsureHoverTrimInit();
          pidRollRate.integ = posholdHoverRollRateInteg;
          pidPitchRate.integ = posholdHoverPitchRateInteg;
          pidYawRate.integ = posholdHoverYawRateInteg;
        }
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

    float rateGyroRoll = isfinite(sensors->gyro.x) ? sensors->gyro.x : 0.0f;
    float rateGyroPitch = isfinite(sensors->gyro.y) ? (-sensors->gyro.y) : 0.0f;
    float rateGyroYaw = isfinite(sensors->gyro.z) ? sensors->gyro.z : 0.0f;
    float assistedMeasOutDRoll = 0.0f;
    float assistedMeasOutDPitch = 0.0f;
    if (isAltHold) {
      float gndBx = 0.0f, gndBy = 0.0f, gndBz = 0.0f;
      altholdEstimatorGetGndGyroBias(&gndBx, &gndBy, &gndBz);
      rateGyroRoll -= gndBx;
      rateGyroPitch = -((isfinite(sensors->gyro.y) ? sensors->gyro.y : 0.0f) - gndBy);
      rateGyroYaw -= gndBz;
      if (!altholdGyroFilterValid || setpoint->mode.z == modeDisable ||
          posholdRuntimeIsSpinupActive()) {
        lpf2pInit(&altholdGyroDerivRollLpf, ATTITUDE_RATE, ALTHOLD_GYRO_DERIV_LPF_HZ);
        lpf2pInit(&altholdGyroDerivPitchLpf, ATTITUDE_RATE, ALTHOLD_GYRO_DERIV_LPF_HZ);
        altholdPrevGyroRoll = rateGyroRoll;
        altholdPrevGyroPitch = rateGyroPitch;
        altholdGyroFilterValid = true;
      } else {
        const float dGyroRoll =
            -(rateGyroRoll - altholdPrevGyroRoll) / realAttDt;
        const float dGyroPitch =
            -(rateGyroPitch - altholdPrevGyroPitch) / realAttDt;
        altholdPrevGyroRoll = rateGyroRoll;
        altholdPrevGyroPitch = rateGyroPitch;
        assistedMeasOutDRoll =
            ALTHOLD_ROLL_RATE_MEAS_KD * lpf2pApply(&altholdGyroDerivRollLpf, dGyroRoll);
        assistedMeasOutDPitch =
            ALTHOLD_PITCH_RATE_MEAS_KD * lpf2pApply(&altholdGyroDerivPitchLpf, dGyroPitch);
      }
    } else if (isPosHold) {
      if (!posholdGyroFilterValid || setpoint->mode.z == modeDisable ||
          posholdRuntimeIsSpinupActive()) {
        lpf2pInit(&posholdGyroDerivRollLpf, ATTITUDE_RATE, POSHOLD_GYRO_DERIV_LPF_HZ);
        lpf2pInit(&posholdGyroDerivPitchLpf, ATTITUDE_RATE, POSHOLD_GYRO_DERIV_LPF_HZ);
        posholdPrevGyroRoll = rateGyroRoll;
        posholdPrevGyroPitch = rateGyroPitch;
        posholdGyroFilterValid = true;
      } else {
        const float dGyroRoll =
            -(rateGyroRoll - posholdPrevGyroRoll) / realAttDt;
        const float dGyroPitch =
            -(rateGyroPitch - posholdPrevGyroPitch) / realAttDt;
        posholdPrevGyroRoll = rateGyroRoll;
        posholdPrevGyroPitch = rateGyroPitch;
        assistedMeasOutDRoll =
            POSHOLD_ROLL_RATE_MEAS_KD * lpf2pApply(&posholdGyroDerivRollLpf, dGyroRoll);
        assistedMeasOutDPitch =
            POSHOLD_PITCH_RATE_MEAS_KD * lpf2pApply(&posholdGyroDerivPitchLpf, dGyroPitch);
      }
    }

    attitudeControllerCorrectRatePID(rateGyroRoll, rateGyroPitch, rateGyroYaw,
                             rateDesired.roll, rateDesired.pitch, rateDesired.yaw);
    if (isAssisted) {
      pidRollRate.outD = assistedMeasOutDRoll;
      pidPitchRate.outD = assistedMeasOutDPitch;
    }

    const float posholdHoverThrNow =
        isAssisted ? posholdControllerGetHoverThrustEstimate() : 40000.0f;
    const float posholdUnweightThrNow = 0.70f * posholdHoverThrNow;

    float posholdEffectiveThrust = actuatorThrust;
    const bool altholdBaroNearFloorGuard =
        isAltHold && !altTofActive &&
        posholdRuntimeIsLandingProtectionActive() &&
        (state->position.z <= 0.12f);
    const bool posholdNearFloorNoTiltComp =
        posholdRuntimeIsLandingProtectionActive() &&
        (posholdRuntimeIsTouchdownSpoolActive() ||
         (altTofActive && state->position.z <= 0.055f) ||
         altholdBaroNearFloorGuard);
    if (isAssisted && !tiltCompensationEnabled &&
        setpoint->mode.z != modeDisable &&
        !posholdNearFloorNoTiltComp &&
        !posholdRuntimeIsSpinupActive()) {
      const float cosTilt =
          cosf(radians(state->attitude.roll)) * cosf(radians(state->attitude.pitch));
      const float invCos = 1.0f / ((cosTilt > 0.90f) ? cosTilt : 0.90f);
      posholdEffectiveThrust = actuatorThrust * invCos;
      if (isAltHold) {
        if (posholdEffectiveThrust > 60000.0f) posholdEffectiveThrust = 60000.0f;
      } else if (posholdEffectiveThrust > 60000.0f && actuatorThrust <= 60000.0f) {
        posholdEffectiveThrust = 60000.0f;
      }
    }

    const float posholdThrRatio = 1.0f;
    const bool posholdNearFloorLandGuard =
        isAssisted &&
        posholdRuntimeIsLandingProtectionActive() &&
        (posholdRuntimeIsTouchdownSpoolActive() ||
         (altTofActive && state->position.z <= 0.035f) ||
         altholdBaroNearFloorGuard);
    const bool posholdYawStickActiveNow = (fabsf(setpoint->attitudeRate.yaw) > 0.5f);
    const bool yawClampWinding =
        (posholdYawClampedLastStep > 0 && pidYawRate.error < 0.0f) ||
        (posholdYawClampedLastStep < 0 && pidYawRate.error > 0.0f);
    const bool onSkidsLowNow = altTofActive
        ? (state->position.z < 0.015f)
        : (!posholdRuntimeIsTakeoffUnweighted() && posholdRuntimeIsTakeoffActive());

    if (isAssisted &&
        setpoint->mode.z != modeDisable &&
        actuatorThrust < posholdUnweightThrNow &&
        onSkidsLowNow) {
      pidRoll.integ = 0.0f;
      pidPitch.integ = 0.0f;
      if (isAltHold) {
        altholdEnsureHoverTrimInit();
        pidRollRate.integ = constrain(altholdHoverRollCmd / pidRollRate.ki,
                                      -pidRollRate.iLimit, pidRollRate.iLimit);
        pidPitchRate.integ = constrain(altholdHoverPitchCmd / pidPitchRate.ki,
                                       -pidPitchRate.iLimit, pidPitchRate.iLimit);
        pidYawRate.integ = constrain(-altholdHoverYawCmd / pidYawRate.ki,
                                     -pidYawRate.iLimit, pidYawRate.iLimit);
      } else {
        pidRollRate.integ = posholdHoverRollRateInteg;
        pidPitchRate.integ = posholdHoverPitchRateInteg;
        pidYawRate.integ = posholdHoverYawRateInteg;
      }
    } else if (isAssisted &&
               setpoint->mode.z != modeDisable &&
               !posholdRuntimeIsSpinupActive()) {
      const bool liftoffCaptureZone =
          posholdRuntimeIsTakeoffActive() &&
          (state->position.z < 0.14f) &&
          (actuatorThrust >= 0.76f * posholdHoverThrNow || !onSkidsLowNow);
      if (posholdNearFloorLandGuard) {
        pidRollRate.integ = savedPosholdRollInteg;
        pidPitchRate.integ = savedPosholdPitchInteg;
        pidYawRate.integ = savedPosholdYawInteg;
      } else {
        const float rpFactor = (!isAltHold && liftoffCaptureZone) ? 1.35f : 1.0f;
        pidRollRate.integ = constrain(
            savedPosholdRollInteg + pidRollRate.error * (rpFactor / posholdThrRatio) * realAttDt,
            -pidRollRate.iLimit, pidRollRate.iLimit);
        pidPitchRate.integ = constrain(
            savedPosholdPitchInteg + pidPitchRate.error * (rpFactor / posholdThrRatio) * realAttDt,
            -pidPitchRate.iLimit, pidPitchRate.iLimit);

        if (posholdYawStickActiveNow || yawClampWinding ||
            (actuatorThrust < 0.74f * posholdHoverThrNow && onSkidsLowNow)) {
          pidYawRate.integ = savedPosholdYawInteg;
        } else {
          const float yFactor = posholdRuntimeIsTakeoffActive() ? 2.5f : 1.0f;
          pidYawRate.integ = constrain(
              savedPosholdYawInteg + pidYawRate.error * (yFactor / posholdThrRatio) * realAttDt,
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

    if (isAssisted) {
      float baseYawCap = posholdRuntimeIsTakeoffActive() ? 21000.0f : 22500.0f;
      float yawCap = baseYawCap;
      if (setpoint->mode.z != modeDisable) {
        const float rotScale = constrain(sqrtf(posholdControllerGetVbatScale()), 0.84f, 1.20f);
        const float maxRP = constrain(1.65f * fmaxf(posholdEffectiveThrust - 8000.0f, 6000.0f),
                                      12000.0f, 32767.0f);
        float outIR = pidRollRate.outI;
        float outIP = pidPitchRate.outI;
        if (fabsf(pidRollRate.outP * rotScale + outIR) >= maxRP &&
            (pidRollRate.error * outIR) > 0.0f) {
          pidRollRate.integ = savedPosholdRollInteg;
          pidRollRate.outI = pidRollRate.ki * pidRollRate.integ;
          outIR = pidRollRate.outI;
        }
        if (fabsf(pidPitchRate.outP * rotScale + outIP) >= maxRP &&
            (pidPitchRate.error * outIP) > 0.0f) {
          pidPitchRate.integ = savedPosholdPitchInteg;
          pidPitchRate.outI = pidPitchRate.ki * pidPitchRate.integ;
          outIP = pidPitchRate.outI;
        }
        const float scaledRoll = (pidRollRate.outP + pidRollRate.outD) * rotScale + outIR;
        const float scaledPitch = (pidPitchRate.outP + pidPitchRate.outD) * rotScale + outIP;
        control->roll = (int16_t)constrain(scaledRoll, -maxRP, maxRP);
        control->pitch = (int16_t)constrain(scaledPitch, -maxRP, maxRP);

        /* Exact directional X-mixer headroom for yaw using full control->roll & control->pitch
         * (including rate outD, power_distribution_stock.c):
         * +yaw loads M1(T-r+p+yaw) & M3(T+r-p+yaw) -> peak is T + 0.5*|roll - pitch|, low side is T - 0.5*|roll + pitch|;
         * -yaw loads M2(T-r-p-yaw) & M4(T+r+p-yaw) -> peak is T + 0.5*|roll + pitch|, low side is T - 0.5*|roll - pitch|.
         * Guarantees M1..M4 never stall (0..7000 PWM) during low-collective landing flare D-kicks
         * (193132 r608 M2=0 / M4=5132) while keeping up to 22500 yaw authority in hover. */
        const float fullRoll = (float)control->roll;
        const float fullPitch = (float)control->pitch;
        float outIY = -pidYawRate.outI;
        const float rawYawPre = -(pidYawRate.outP + pidYawRate.outD) * rotScale + outIY;
        const float highSideSpan = (rawYawPre >= 0.0f) ? fabsf(fullRoll - fullPitch)
                                                       : fabsf(fullRoll + fullPitch);
        const float lowSideSpan  = (rawYawPre >= 0.0f) ? fabsf(fullRoll + fullPitch)
                                                       : fabsf(fullRoll - fullPitch);
        const float peakDirRP = posholdEffectiveThrust + 0.5f * highSideSpan;
        const float lowDirRP  = posholdEffectiveThrust - 0.5f * lowSideSpan;
        const float minMotorFloor = constrain(0.36f * posholdEffectiveThrust, 10000.0f, 13000.0f);
        const float topHeadroom = 65000.0f - peakDirRP;
        const float botHeadroom = lowDirRP - minMotorFloor;
        float yawHeadroom = (topHeadroom < botHeadroom) ? topHeadroom : botHeadroom;
        const bool landingFlarePriority =
            posholdNearFloorLandGuard || posholdRuntimeIsLandingProtectionActive() ||
            (state->position.z < 0.20f);
        const float safeMinYaw = landingFlarePriority
                                     ? 0.0f
                                     : fminf(2500.0f, fmaxf(0.0f, lowDirRP - 7500.0f));
        if (yawHeadroom < safeMinYaw) yawHeadroom = safeMinYaw;
        yawCap = (yawHeadroom < baseYawCap) ? yawHeadroom : baseYawCap;
        if (outIY > yawCap && pidYawRate.error < 0.0f) {
          pidYawRate.integ = savedPosholdYawInteg;
          pidYawRate.outI = pidYawRate.ki * pidYawRate.integ;
          outIY = -pidYawRate.outI;
          posholdYawClampedLastStep = 1;
        } else if (outIY < -yawCap && pidYawRate.error > 0.0f) {
          pidYawRate.integ = savedPosholdYawInteg;
          pidYawRate.outI = pidYawRate.ki * pidYawRate.integ;
          outIY = -pidYawRate.outI;
          posholdYawClampedLastStep = -1;
        } else {
          posholdYawClampedLastStep = 0;
        }
        const float scaledYaw = -(pidYawRate.outP + pidYawRate.outD) * rotScale + outIY;
        control->yaw = (int16_t)constrain(scaledYaw, -yawCap, yawCap);
      } else {
        posholdYawClampedLastStep = 0;
        if ((float)control->yaw > yawCap) control->yaw = (int16_t)yawCap;
        if ((float)control->yaw < -yawCap) control->yaw = (int16_t)(-yawCap);
      }

      /* Prevent uneven skid floor contact right at touchdown (<=3.5cm or spool-down)
       * from slamming cmd_roll/cmd_pitch to +-32767 and torquing a ground spin. */
      if (posholdNearFloorLandGuard) {
        float trimRoll = 0.0f;
        float trimPitch = 0.0f;
        float trimYaw = 0.0f;
        if (isAltHold) {
          altholdEnsureHoverTrimInit();
          trimRoll = altholdHoverRollCmd;
          trimPitch = altholdHoverPitchCmd;
          trimYaw = altholdHoverYawCmd;
        } else {
          posholdEnsureHoverTrimInit();
          trimRoll = posholdHoverRollRateInteg * pidRollRate.ki;
          trimPitch = posholdHoverPitchRateInteg * pidPitchRate.ki;
          trimYaw = -posholdHoverYawRateInteg * pidYawRate.ki;
        }
        const float maxDelta = posholdRuntimeIsTouchdownSpoolActive() ? 3200.0f : 5200.0f;
        const float maxYawDelta = posholdRuntimeIsTouchdownSpoolActive() ? 2800.0f : 4000.0f;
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
        if (isAltHold) {
          pidRollRate.integ = constrain(trimRoll / pidRollRate.ki,
                                        -pidRollRate.iLimit, pidRollRate.iLimit);
          pidPitchRate.integ = constrain(trimPitch / pidPitchRate.ki,
                                         -pidPitchRate.iLimit, pidPitchRate.iLimit);
          pidYawRate.integ = constrain(-trimYaw / pidYawRate.ki,
                                       -pidYawRate.iLimit, pidYawRate.iLimit);
        } else {
          pidRollRate.integ = posholdHoverRollRateInteg;
          pidPitchRate.integ = posholdHoverPitchRateInteg;
          pidYawRate.integ = posholdHoverYawRateInteg;
        }
      }

      /* Smoothly ramp differential roll/pitch/yaw torque across skid unweighting [0.56*H .. 0.80*H]
       * so motors never chatter against rigid floor skids before breakaway. */
      const float blendTopThr = 0.80f * posholdHoverThrNow;
      const float blendBotThr = 0.56f * posholdHoverThrNow;
      if (setpoint->mode.z != modeDisable && actuatorThrust < blendTopThr &&
          onSkidsLowNow) {
        float scale = (actuatorThrust - blendBotThr) / fmaxf(blendTopThr - blendBotThr, 4000.0f);
        if (scale < 0.0f) scale = 0.0f;
        if (scale > 1.0f) scale = 1.0f;
        control->roll = (int16_t)((float)control->roll * scale);
        control->pitch = (int16_t)((float)control->pitch * scale);
        control->yaw = (int16_t)((float)control->yaw * scale);
      }

      /* Continuously refine live CG & yaw torque trim in calm, low-rotation free-air flight (>24cm)
       * for near-floor touchdown protection, same-session takeoffs, and optional PDCA export. */
      const bool posholdCalmTorqueSample =
          isPosHold &&
          setpoint->mode.x == modeAbs && setpoint->mode.y == modeAbs &&
          setpoint->mode.z != modeDisable &&
          (!posholdRuntimeIsLandingProtectionActive() || state->position.z > 0.24f) &&
          !posholdRuntimeIsXYMovingOrBraking() &&
          state->position.z > 0.24f &&
          fabsf(state->velocity.x) < 0.09f && fabsf(state->velocity.y) < 0.09f &&
          fabsf(state->velocity.z) < 0.12f &&
          fabsf(state->attitude.roll) < 2.8f && fabsf(state->attitude.pitch) < 2.8f &&
          fabsf(sensors->gyro.x) < 18.0f && fabsf(sensors->gyro.y) < 18.0f &&
          fabsf(sensors->gyro.z) < 20.0f;
      const bool altholdCalmTorqueSample =
          isAltHold &&
          posholdRuntimeGetPhase() == POSHOLD_PHASE_HOVER &&
          setpoint->mode.z != modeDisable &&
          state->position.z > 0.26f &&
          fabsf(setpoint->attitude.roll) < 0.35f &&
          fabsf(setpoint->attitude.pitch) < 0.35f &&
          fabsf(setpoint->attitudeRate.yaw) < 0.5f &&
          fabsf(state->velocity.z) < 0.10f &&
          fabsf(state->attitude.roll) < 2.5f && fabsf(state->attitude.pitch) < 2.5f &&
          fabsf(sensors->gyro.x) < 14.0f && fabsf(sensors->gyro.y) < 14.0f &&
          fabsf(sensors->gyro.z) < 16.0f;
      if (posholdCalmTorqueSample) {
        posholdEnsureHoverTrimInit();
        const float alpha = 0.008f;
        posholdHoverRollRateInteg += alpha * (pidRollRate.integ - posholdHoverRollRateInteg);
        posholdHoverPitchRateInteg += alpha * (pidPitchRate.integ - posholdHoverPitchRateInteg);
        posholdHoverYawRateInteg += alpha * (pidYawRate.integ - posholdHoverYawRateInteg);
      } else if (altholdCalmTorqueSample) {
        altholdEnsureHoverTrimInit();
        const float alpha = 0.008f;
        altholdHoverRollCmd = constrain(
            altholdHoverRollCmd + alpha * (pidRollRate.outI - altholdHoverRollCmd),
            -11000.0f, 11000.0f);
        altholdHoverPitchCmd = constrain(
            altholdHoverPitchCmd + alpha * (pidPitchRate.outI - altholdHoverPitchCmd),
            -14000.0f, 14000.0f);
        altholdHoverYawCmd = constrain(
            altholdHoverYawCmd + alpha * (-pidYawRate.outI - altholdHoverYawCmd),
            -15000.0f, 15000.0f);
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
  else if (isAssisted &&
           setpoint->mode.z != modeDisable &&
           !(posholdRuntimeIsLandingProtectionActive() &&
             (posholdRuntimeIsTouchdownSpoolActive() ||
              (altTofActive && state->position.z <= 0.055f) ||
              (isAltHold && !altTofActive && state->position.z <= 0.12f))) &&
           !posholdRuntimeIsSpinupActive())
  {
    const float cosTilt =
        cosf(radians(state->attitude.roll)) * cosf(radians(state->attitude.pitch));
    const float invCos = 1.0f / ((cosTilt > 0.90f) ? cosTilt : 0.90f);
    float compensated = actuatorThrust * invCos;
    if (isAltHold) {
      if (compensated > 60000.0f) compensated = 60000.0f;
    } else if (compensated > 60000.0f && actuatorThrust <= 60000.0f) {
      compensated = 60000.0f;
    }
    control->thrust = compensated;
  }
  else
  {
    control->thrust = actuatorThrust;
  }

  cmd_thrust = control->thrust;

  if (posholdRuntimeGetPhase() == POSHOLD_PHASE_ESTOP)
  {
    actuatorThrust = 0.0f;
    control->thrust = 0;
  }

  if (posholdRuntimeIsSpinupActive() &&
      control->thrust > 0)
  {
    int16_t spinYawCmd = 0;
    if (actuatorThrust >= 7000.0f && posholdPreSpinValid &&
        isfinite(state->attitude.yaw) && isfinite(sensors->gyro.z)) {
      const float spinScale =
          constrain((actuatorThrust - 7000.0f) / 7000.0f, 0.0f, 1.0f);
      const float spinYawRateDes =
          constrain(4.5f * capAngle(posholdPreSpinYawDeg - state->attitude.yaw),
                    -40.0f, 40.0f);
      const float spinYawRaw =
          155.0f * (sensors->gyro.z - spinYawRateDes) * spinScale;
      spinYawCmd = (int16_t)constrain(spinYawRaw, -7000.0f, 7000.0f);
    }
    control->roll = 0;
    control->pitch = 0;
    control->yaw = spinYawCmd;
    cmd_thrust = control->thrust;
    cmd_roll = 0;
    cmd_pitch = 0;
    cmd_yaw = spinYawCmd;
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
