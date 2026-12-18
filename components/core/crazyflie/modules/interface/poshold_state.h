#ifndef POSHOLD_STATE_H_
#define POSHOLD_STATE_H_

#include <stdbool.h>
#include <stdint.h>
#include "stabilizer_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  POSHOLD_PHASE_GROUND  = 0,
  POSHOLD_PHASE_SPINUP  = 1,
  POSHOLD_PHASE_TAKEOFF = 2,
  POSHOLD_PHASE_HOVER   = 3,
  POSHOLD_PHASE_LANDING = 4,
  POSHOLD_PHASE_ESTOP   = 5,
} poshold_phase_t;

typedef enum {
  POSHOLD_REASON_NONE              = 0,
  POSHOLD_REASON_WRONG_MODE        = 1,
  POSHOLD_REASON_ESTOP             = 2,
  POSHOLD_REASON_TUMBLED           = 3,
  POSHOLD_REASON_MOTORS_LOCKED     = 4,
  POSHOLD_REASON_LOW_BATTERY       = 5,
  POSHOLD_REASON_TILT_EXCESSIVE    = 6,
  POSHOLD_REASON_TOF_STALE         = 7,
  POSHOLD_REASON_FLOW_STALE        = 8,
  POSHOLD_REASON_TAKEOFF_TIMEOUT   = 9,
  POSHOLD_REASON_MANUAL_LAND       = 10,
  POSHOLD_REASON_LINK_LOST         = 11,
  POSHOLD_REASON_LANDED            = 12,
  POSHOLD_REASON_TOF_DEAD          = 13,
  POSHOLD_REASON_TOF_TOO_HIGH      = 14,
  POSHOLD_REASON_PROP_MOTOR_FAULT  = 15,
  POSHOLD_REASON_BARO_NOT_READY    = 16,
  POSHOLD_REASON_TOF_OUT_OF_RANGE  = 17,
  POSHOLD_REASON_IMU_NOT_CALIBRATED = 18,
} poshold_reason_t;

typedef enum {
  POSHOLD_CMD_NONE           = 0,
  POSHOLD_CMD_TAKEOFF        = 1,
  POSHOLD_CMD_LAND           = 2,
  POSHOLD_CMD_ESTOP          = 3,
  POSHOLD_CMD_CLEAR_ESTOP    = 4,
  POSHOLD_CMD_PDCA_LEARN_OFF = 5,
  POSHOLD_CMD_PDCA_LEARN_ON  = 6,
  POSHOLD_CMD_ARM_IDLE       = 7,
} poshold_cmd_t;

typedef struct {
  float    climbNorm;           /* [-1, +1], left stick vertical (0 = hold height) */
  float    yawRateDegS;         /* deg/s, left stick horizontal */
  float    bodyVxNorm;          /* [-1, +1], right stick forward/back (+forward) */
  float    bodyVyNorm;          /* [-1, +1], right stick left/right (+left) */
  float    rollDegCmd;          /* deg, right stick roll + Web UI rollTrim in ALTHOLD */
  float    pitchDegCmd;         /* deg, right stick pitch + Web UI pitchTrim in ALTHOLD */
  bool     inPosHoldMode;
  bool     inAltHoldMode;
  bool     inStabilizeMode;
  uint8_t  altSensorCfg;        /* 1 = BARO_ONLY, 2 = TOF_ONLY, 3 = BARO_TOF */
  bool     altEstReady;         /* altitude estimator initialized & reference valid */
  bool     altTofActive;        /* ToF currently active & reliable in height domain */
  bool     altTofRangeExceeded; /* ToF ceiling exceeded while I2C polling alive */
  bool     attitudeStationary;  /* low gyro XY & low vertical acc for baro touchdown */
  bool     deepThrustDeficit;   /* collective <= 64% hover thrust during touchdown */
  bool     motorsLocked;
  bool     tumbled;
  bool     batteryCritical;
  bool     tofAlive;            /* VL53L1X I2C polling alive within 400 ms */
  bool     tofValidFresh;       /* VL53L1X RANGE_VALID within 400 ms (used airborne) */
  bool     tofEkfFresh;         /* Estimator received ToF (valid or ground near-field) within 400 ms */
  float    tofHeightM;          /* downward ToF range in meters (0.0 m valid on ground) */
  int16_t  tofRawMm;            /* signed raw VL53L1X RangeMilliMeter */
  uint8_t  tofRawStatus;        /* raw VL53L1X RangeStatus */
  bool     flowAlive;           /* PMW3901 SPI polling alive within 400 ms */
  bool     flowMotionFresh;     /* PMW3901 motion==0xB0 within 500 ms (diagnostic) */
  uint8_t  flowSqual;           /* PMW3901 surface quality (0 = unknown/legacy caller) */
  bool     thrustDeficitTouchdown; /* collective dropped <=78-80% hover thrust near floor */
  bool     highThrustNoLift;       /* collective >=118% hover thrust during takeoff */
  uint32_t linkAgeMs;           /* elapsed ms since last valid control packet */
} poshold_input_t;

typedef struct {
  poshold_phase_t  phase;
  poshold_reason_t reason;
  uint32_t         phaseStartMs;
  uint32_t         lastUpdateMs;
  uint32_t         touchdownStartMs;
  uint32_t         nearGroundDescendStartMs;
  uint32_t         tofOorStartMs;
  uint32_t         xyBrakeStartMs;
  uint32_t         xyBrakeCalmStartMs;
  uint32_t         xyLockStartMs;
  uint32_t         pendingTakeoffUntilMs;
  uint32_t         pendingArmIdleUntilMs;
  uint32_t         armedIdleStartMs;
  uint32_t         armedIdleRemainMs;
  uint32_t         propTestSpinMs;
  uint32_t         highThrustNoLiftStartMs;

  float            groundZ;
  float            takeoffTargetZ;
  float            targetZ;
  float            holdX;
  float            holdY;
  float            cmdVxBody;
  float            cmdVyBody;
  float            hoverEntryStickRamp;

  bool             xyLocked;
  bool             xyMoving;
  bool             xyBraking;
  bool             takeoffUnweighted;
  bool             landingProtection;
  bool             touchdownSpoolActive;
  bool             landingVelModeLatch;
  bool             spinupActive;
  bool             armedIdleActive;
  bool             propTestActive;
} poshold_state_t;

typedef struct {
  uint32_t uptimeMs;
  uint8_t  flightMode;
  uint8_t  phase;
  uint8_t  reason;
  float    targetX;
  float    targetY;
  float    targetZ;
  float    estX;
  float    estY;
  float    estZ;
  float    estVx;
  float    estVy;
  float    estVz;
  float    roll;
  float    pitch;
  float    yaw;
  float    cmdThrust;
  float    cmdRoll;
  float    cmdPitch;
  float    cmdYaw;
  uint16_t m1;
  uint16_t m2;
  uint16_t m3;
  uint16_t m4;
  uint16_t tofMm;
  int16_t  tofRawMm;
  uint8_t  tofRawStatus;
  uint8_t  tofOk;
  uint16_t tofPollAgeMs;
  uint16_t tofValidAgeMs;
  uint16_t tofEkfAgeMs;
  uint8_t  flowMotion;
  uint8_t  flowSqual;
  uint16_t flowShutter;
  int16_t  flowDx;
  int16_t  flowDy;
  uint16_t flowPollAgeMs;
  uint16_t flowMotionAgeMs;
  float    batteryV;
  uint16_t linkAgeMs;
} poshold_log_sample_t;

void posholdStateInit(poshold_state_t *ctx);

void posholdStateStep(poshold_state_t *ctx,
                      setpoint_t *setpoint,
                      const state_t *state,
                      const poshold_input_t *input,
                      poshold_cmd_t cmd,
                      uint32_t nowMs);

const char *posholdPhaseName(poshold_phase_t phase);
const char *posholdReasonName(poshold_reason_t reason);

/* Global assisted-flight runtime hooks active in POSHOLD_MODE and ALTHOLD_MODE. */
void posholdRuntimeReset(void);
bool posholdRuntimeRequestCommand(poshold_cmd_t cmd);
bool posholdRuntimeIsSpinupActive(void);
bool posholdRuntimeIsTakeoffActive(void);
bool posholdRuntimeIsTakeoffUnweighted(void);
bool posholdRuntimeIsTakeoffFlowReady(void);
bool posholdRuntimeIsLandingProtectionActive(void);
bool posholdRuntimeIsTouchdownSpoolActive(void);
bool posholdRuntimeIsXYLockedHover(void);
bool posholdRuntimeIsXYStickActive(void);
bool posholdRuntimeIsXYMovingOrBraking(void);
poshold_phase_t posholdRuntimeGetPhase(void);
poshold_reason_t posholdRuntimeGetReason(void);
float posholdRuntimeGetTargetZ(void);
uint32_t posholdRuntimeGetArmedIdleRemainMs(void);
void posholdRuntimeReportPropMotorFault(void);
void posholdRuntimeGetLatestSample(poshold_log_sample_t *out);
uint32_t posholdRuntimeGetRingLogCount(void);
bool posholdRuntimeGetRingLogEntry(uint32_t indexFromOldest, poshold_log_sample_t *out);

typedef enum {
  MOTOR_CHECK_STATE_IDLE    = 0,
  MOTOR_CHECK_STATE_RUNNING = 1,
  MOTOR_CHECK_STATE_DONE    = 2,
} motor_check_state_t;

/* Per-motor 2-bit flags ((flags >> (2*i)) & 0x03): 0=OK, 1=vibration high, 2=heavy load, 3=no-spin/stall */
typedef struct {
  uint8_t  seq;
  uint8_t  state;
  uint8_t  activeMotor; /* 0 = none/all, 1..4 = M1..M4 during single-motor check */
  uint8_t  flags;
  uint16_t vibMg[4];    /* dynamic high-frequency IMU vibration RMS above baseline (mg equiv) */
  uint16_t sagMv[4];    /* loaded battery voltage sag during single-motor pulse (mV) */
} motor_check_result_t;

bool posholdRuntimeIsMotorCheckRunning(void);
bool posholdRuntimeGetMotorCheckOverride(uint16_t motorOut[4]);
void posholdRuntimeGetMotorCheckResult(motor_check_result_t *out);

/* Cross-module estimator & adaptive trim hooks. */
bool posholdEstimatorIsStationaryForZeroFlow(void);
bool posholdEstimatorAllowSubpixelZeroFlow(uint8_t zeroStreak);
void posholdEstimatorResetFlowGyroWindow(void);
float posholdControllerGetHoverThrustEstimate(void);
float posholdControllerGetVbatScale(void);
void posholdControllerGetHoverTiltTrim(float *rollTrimDeg, float *pitchTrimDeg);
void posholdControllerSetHoverTiltTrim(float rollTrimDeg, float pitchTrimDeg);
float posholdControllerGetLearnedHoverNorm(void);
void posholdControllerSetLearnedHoverNorm(float hoverNorm);
void posholdAttitudeGetHoverTorqueTrim(float *rollCmd, float *pitchCmd, float *yawCmd);
void posholdAttitudeSetHoverTorqueTrim(float rollCmd, float pitchCmd, float yawCmd);
void posholdAttitudeRescaleHoverRef(float oldHoverRef, float newHoverRef);
void posholdEstimatorGetHoverAccBias(float *bx, float *by);
void posholdEstimatorSetHoverAccBias(float bx, float by);

/* Dedicated ALTHOLD_MODE-only calibration & trim hooks (strictly isolated from POSHOLD PDCA). */
void altholdEstimatorGetGndGyroBias(float *bxDegS, float *byDegS, float *bzDegS);
void altholdControllerSetHoverNorm(float hoverNorm);
float altholdControllerGetHoverNorm(void);
void altholdAttitudeSetHoverTorqueTrim(float rollCmd, float pitchCmd, float yawCmd);
void altholdAttitudeGetHoverTorqueTrim(float *rollCmd, float *pitchCmd, float *yawCmd);

/* Persistent NVS PDCA (Plan -> Do -> Check -> Act) self-learning lifecycle. */
void posholdCalibEnsureLoaded(void);
void posholdCalibNotifyHoverSample(void);
void posholdPdcaSetLearningEnabled(bool enabled);
bool posholdPdcaIsLearningEnabled(void);
bool posholdPdcaHasStoredNvsCalib(void);
void posholdPdcaRecordHoverSample(float hoverThrustNormSample,
                                  float rollTiltDeg,
                                  float pitchTiltDeg);
void posholdCalibServiceBackground(void);

#ifdef __cplusplus
}
#endif

#endif /* POSHOLD_STATE_H_ */
