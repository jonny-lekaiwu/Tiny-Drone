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
 * Copyright (C) 2011-2017 Bitcraze AB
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
 *
 */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "nvs_flash.h"
#include "nvs.h"
#include "crtp_commander.h"
#include "crtp_commander_high_level.h"
#include "commander.h"
#include "stabilizer.h"
#include "estimator.h"
#include "estimator_kalman.h"
#include "controller_pid.h"
#include "poshold_state.h"
#include "zranger2.h"
#include "flowdeck_v1v2.h"
#include "crtp.h"
#include "param.h"
#include "FreeRTOS.h"
#include "task.h"
#include "num.h"
#include "range.h"
#include "position_estimator.h"
#include "position_controller.h"
#include "pm_esplane.h"
#include "sitaw.h"
#include "motors.h"
#include "sensors.h"
#include "config.h"
#include "stm32_legacy.h"
#define DEBUG_MODULE "MODE"
#include "debug_cf.h"

#define MIN_THRUST  1000
#define MAX_THRUST  60000
#define MANUAL_LOW_BATTERY_MAX_THRUST 32767U

// A wide center dead zone makes altitude hold tolerant of joystick noise and
// small centering errors. Outside the dead zone the command is re-scaled so
// the full stick range is still available.
#define ALT_HOLD_THRUST_CENTER    32767U
#define ALT_HOLD_THRUST_DEADZONE  5000U
#define ALT_HOLD_MAX_RISE_SPEED   0.30f
#define ALT_HOLD_MAX_FALL_SPEED   0.10f
#define BAROMETER_MAX_RISE_SPEED     0.30f
#define BAROMETER_MAX_FALL_SPEED     0.05f
#define ALT_HOLD_LANDING_SPEED    0.04f
#define ALT_HOLD_TAKEOFF_SPEED    0.12f
#define ALT_HOLD_LOW_SPEED        0.10f
#define ALT_HOLD_LOW_HEIGHT_MM    250.0f
#define ALT_HOLD_TAKEOFF_RAMP_MS  2500U
#define ALT_HOLD_MIN_HEIGHT_MM    100.0f//100.0f
#define ALT_HOLD_MAX_HEIGHT_MM    2000.0f
#define ALT_HOLD_SLOWDOWN_MM      1700.0f
#define ALT_HOLD_RELEASE_MM       1850.0f
#define THRUST_MIN                400//1600
#define ALT_HOLD_UNLOCK_THRUST          200U
#define ALT_HOLD_ENGAGE_HEIGHT_MM       150.0f
#define ALT_HOLD_ENGAGE_RELEASE_MM       80.0f
#define ALT_HOLD_ENGAGE_CONFIRM_MS      250U
#define ALT_HOLD_TAKEOVER_SETTLE_MS     600U
#define ALT_HOLD_ONE_KEY_TAKEOFF_MS     2500U
#define ALT_HOLD_LANDING_HEIGHT_MM      600.0f
#define ALT_HOLD_LANDING_THRUST_MAX     300U
#define ALT_HOLD_NEGATIVE_STOP_HEIGHT_MM (-150.0f)
#define ALT_HOLD_LANDING_CONFIRM_MS      600U
#define ALT_HOLD_LANDING_SETTLE_MS      3000U
#define ALT_HOLD_RESET_MIN_WAIT_MS       500U
#define ALT_HOLD_RESET_STABLE_MS         300U
#define ALT_HOLD_RESET_MAX_WAIT_MS       1200U
#define ALT_HOLD_RESET_STABLE_RANGE_M    0.10f
#define MANUAL_LOW_BATTERY_LANDING_MS   6000U

/**
 * CRTP commander rpyt packet format
 */
struct CommanderCrtpLegacyValues
{
  float roll;       // deg
  float pitch;      // deg
  float yaw;        // deg
  uint16_t thrust;
} __attribute__((packed));

extern const setpoint_t nullSetpoint;

/**
 * Stabilization modes for Roll, Pitch, Yaw.
 */
typedef enum
{
  RATE    = 0,
  ANGLE   = 1,
} RPYType;

/**
 * Yaw flight Modes
 */
typedef enum
{
  CAREFREE  = 0, // Yaw is locked to world coordinates thus heading stays the same when yaw rotates
  PLUSMODE  = 1, // Plus-mode. Motor M1 is defined as front
  XMODE     = 2, // X-mode. M1 & M4 are defined as front
} YawModeType;

static RPYType stabilizationModeRoll  = ANGLE; // Current stabilization type of roll (rate or angle)
static RPYType stabilizationModePitch = ANGLE; // Current stabilization type of pitch (rate or angle)
static RPYType stabilizationModeYaw   = RATE;  // Current stabilization type of yaw (rate or angle)

static YawModeType yawMode = XMODE;            // Legacy senders use reserved=0
static bool carefreeResetFront;             // Reset what is front in carefree mode
static float carefreeFrontYaw;               // Heading considered front in carefree mode
static bool carefreeFrontValid;
static YawModeType previousYawMode = CAREFREE;

static bool thrustLocked = true;
static bool altHoldMode = false;
static bool posHoldMode = false;
static bool posSetMode = false;
static bool altitudeCeilingActive = false;
static bool altHoldTakeoffReady = false;
static bool altHoldTakeoffActive = false;
static volatile bool altHoldHoverActive = false;
static bool landing = false;
static TickType_t altHoldTakeoffStartTick = 0;
static TickType_t altHoldLandingConditionStartTick = 0;
static TickType_t altHoldLandingCountdownStartTick = 0;
static bool altHoldRelativeResetPending = false;
static TickType_t altHoldRelativeResetStartTick = 0;
static TickType_t altHoldRelativeStableStartTick = 0;
static float altHoldRelativeStableMin = 0.0f;
static float altHoldRelativeStableMax = 0.0f;
static volatile bool lowBatteryAlarmRequested = false;
static volatile bool tumbleAlarmRequested = false;
static portMUX_TYPE activationAlarmMux = portMUX_INITIALIZER_UNLOCKED;
static bool activationAlarmRequested;
static bool activationAlarmIssuedForStick;
static bool activationAlarmPlayed;
static TickType_t activationAlarmLastTick;
static TickType_t activationThrottleLastTick;
static bool tumbleAlarmIssuedForStick = false;
#if ENABLE_LOW_BATTERY_FLIGHT_PROTECTION
static bool lowBatteryAlarmIssuedForStick = false;
static bool posSetLowBatteryLanding = false;
static TickType_t posSetLowBatteryLandingStartTick = 0;
#endif

static FlightMode flight_mode = STABILIZE_MODE;

/* POSHOLD-only runtime state and 20 Hz flight log ring buffer. */
extern uint32_t motor_ratios[];

#define POSHOLD_TOF_FRESH_TIMEOUT_MS   400U
#define POSHOLD_FLOW_ALIVE_TIMEOUT_MS  400U
#define POSHOLD_FLOW_MOTION_TIMEOUT_MS 500U
#define POSHOLD_LOG_CAPACITY           200U
#define POSHOLD_LOG_INTERVAL_MS        50U

static portMUX_TYPE posholdMux = portMUX_INITIALIZER_UNLOCKED;
static poshold_state_t posholdCtx;
static poshold_cmd_t posholdPendingCmd = POSHOLD_CMD_NONE;
static float posholdStickClimbNorm = 0.0f;
static float posholdStickBodyVxNorm = 0.0f;
static float posholdStickBodyVyNorm = 0.0f;
static float posholdStickYawRateDegS = 0.0f;
static float altholdStickRollDeg = 0.0f;
static float altholdStickPitchDeg = 0.0f;
static bool altholdStickCarefree = false;
static poshold_log_sample_t posholdLatestSample;
static poshold_log_sample_t posholdLogRing[POSHOLD_LOG_CAPACITY];
static uint32_t posholdLogHead = 0U;
static uint32_t posholdLogCount = 0U;
static uint32_t posholdLastLogMs = 0U;
static uint8_t posholdLastLoggedPhase = 0xFFU;
static uint8_t posholdLastLoggedReason = 0xFFU;

#define POSHOLD_NVS_NAMESPACE         "poshold"
#define POSHOLD_NVS_KEY               "cal_v1"
#define POSHOLD_NVS_MAGIC             0x50484331UL /* "PHC1" */
#define POSHOLD_NVS_VERSION           1U
#define POSHOLD_MIN_QUAL_HOVER_TICKS  200U         /* >=2.0s clean locked hover at 100 Hz */
#define POSHOLD_PDCA_WARMUP_TICKS     30U          /* 0.30s window warm-up before Huber gate */
#define POSHOLD_PDCA_DIM              8

typedef struct {
  uint32_t magic;
  uint16_t version;
  uint16_t reserved;
  uint32_t flightCount;
  float    hoverThrustNorm;
  float    rollTorqueTrim;
  float    pitchTorqueTrim;
  float    yawTorqueTrim;
  float    rollTiltTrimDeg;
  float    pitchTiltTrimDeg;
  float    accBiasX;
  float    accBiasY;
  uint32_t crc32;
} poshold_nvs_cal_t;

typedef struct {
  uint32_t cleanCount;
  uint32_t rejectedCount;
  float    weightSum;
  float    mean[POSHOLD_PDCA_DIM];
  float    m2[POSHOLD_PDCA_DIM];
} poshold_pdca_cand_t;

static const float posholdPdcaMinBound[POSHOLD_PDCA_DIM] = {
  30500.0f, -10500.0f, -14000.0f, -10500.0f, -3.8f, -3.8f, -0.70f, -0.70f
};
static const float posholdPdcaMaxBound[POSHOLD_PDCA_DIM] = {
  46000.0f,  10500.0f,  14000.0f,  10500.0f,  3.8f,  3.8f,  0.70f,  0.70f
};
/* Per-sample Huber innovation gate during DO: >1.0x rejected (weight=0), >0.5x Huber-downweighted. */
static const float posholdPdcaHuberGate[POSHOLD_PDCA_DIM] = {
  3200.0f, 3000.0f, 3600.0f, 2800.0f, 1.10f, 1.10f, 0.22f, 0.22f
};
/* Intra-flight Welford std consistency gate during CHECK: rejects chaotic/oscillating flights. */
static const float posholdPdcaMaxStd[POSHOLD_PDCA_DIM] = {
  1800.0f, 1800.0f, 2200.0f, 1800.0f, 0.85f, 0.85f, 0.18f, 0.18f
};
/* Per-flight innovation step clamp during ACT: bounds any single flight's shift on prior baseline. */
static const float posholdPdcaMaxStep[POSHOLD_PDCA_DIM] = {
  2200.0f, 2200.0f, 2600.0f, 2400.0f, 0.75f, 0.75f, 0.16f, 0.16f
};

/* Empirically synthesized optimal 8D equilibrium baseline from 13 verified flights
 * (tiny-drone-20261211-154253..155216.csv, N=1332 calm locked-hover samples across
 * 3.39V..3.71V and bright/shutter=8191 lighting). Used immediately when NVS has no
 * user-learned PDCA record or when PDCA learning is disabled on a freshly flashed board. */
#define POSHOLD_OPT_BASE_HOVER_THRUST_NORM   35600.0f
#define POSHOLD_OPT_BASE_ROLL_TORQUE_TRIM    3600.0f
#define POSHOLD_OPT_BASE_PITCH_TORQUE_TRIM  -8550.0f
#define POSHOLD_OPT_BASE_YAW_TORQUE_TRIM     8600.0f
#define POSHOLD_OPT_BASE_ROLL_TILT_TRIM_DEG  0.02f
#define POSHOLD_OPT_BASE_PITCH_TILT_TRIM_DEG -0.08f
#define POSHOLD_OPT_BASE_ACC_BIAS_X          -0.015f
#define POSHOLD_OPT_BASE_ACC_BIAS_Y          0.085f

static volatile bool posholdCalibLoadDone = false;
static volatile bool posholdNvsHasValid = false;
static volatile bool posholdCalibSavePending = false;
static volatile bool posholdPdcaLearningEnabled = false; /* Default OFF; enabled via Web UI Settings */
static volatile bool posholdLiveSessionTrimValid = false;
static volatile uint32_t posholdLiveHoverTicks = 0U;
static volatile uint32_t posholdHoverQualTicks = 0U;
static volatile uint32_t posholdSessionVerifiedFlights = 0U;
static poshold_nvs_cal_t posholdNvsStored;
static poshold_nvs_cal_t posholdNvsPending;
static poshold_pdca_cand_t posholdPdcaCand;

static uint32_t posholdCalcCrc32(const uint8_t *data, size_t len)
{
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint32_t)data[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 1UL) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
    }
  }
  return ~crc;
}

static bool posholdValidateCalib(const poshold_nvs_cal_t *c)
{
  if (!c || c->magic != POSHOLD_NVS_MAGIC || c->version != POSHOLD_NVS_VERSION) {
    return false;
  }
  const uint32_t expectedCrc =
      posholdCalcCrc32((const uint8_t *)c, offsetof(poshold_nvs_cal_t, crc32));
  if (c->crc32 != expectedCrc) {
    return false;
  }
  if (!isfinite(c->hoverThrustNorm) ||
      c->hoverThrustNorm < posholdPdcaMinBound[0] || c->hoverThrustNorm > posholdPdcaMaxBound[0]) {
    return false;
  }
  if (!isfinite(c->rollTorqueTrim) || fabsf(c->rollTorqueTrim) > posholdPdcaMaxBound[1] ||
      !isfinite(c->pitchTorqueTrim) || fabsf(c->pitchTorqueTrim) > posholdPdcaMaxBound[2] ||
      !isfinite(c->yawTorqueTrim) || fabsf(c->yawTorqueTrim) > posholdPdcaMaxBound[3]) {
    return false;
  }
  if (!isfinite(c->rollTiltTrimDeg) || fabsf(c->rollTiltTrimDeg) > posholdPdcaMaxBound[4] ||
      !isfinite(c->pitchTiltTrimDeg) || fabsf(c->pitchTiltTrimDeg) > posholdPdcaMaxBound[5]) {
    return false;
  }
  if (!isfinite(c->accBiasX) || fabsf(c->accBiasX) > posholdPdcaMaxBound[6] ||
      !isfinite(c->accBiasY) || fabsf(c->accBiasY) > posholdPdcaMaxBound[7]) {
    return false;
  }
  return true;
}

static void posholdPdcaResetCandidate(void)
{
  portENTER_CRITICAL(&posholdMux);
  memset(&posholdPdcaCand, 0, sizeof(posholdPdcaCand));
  posholdHoverQualTicks = 0U;
  portEXIT_CRITICAL(&posholdMux);
}

static volatile bool altholdSessionTrimSeeded = false;

static float shapeStabilizeTiltDeg(float rawDeg)
{
  if (!isfinite(rawDeg)) {
    return 0.0f;
  }
  const float mag = fabsf(rawDeg);
  if (mag <= 0.35f) {
    return 0.0f;
  }
  const float sign = (rawDeg >= 0.0f) ? 1.0f : -1.0f;
  const float u = constrain((mag - 0.35f) / (15.0f - 0.35f), 0.0f, 1.0f);
  /* Gentle indoor expo matching ALTHOLD/POSHOLD:
   * 25% stick -> ~1.3 deg, 50% -> ~3.4 deg, 75% -> ~6.1 deg, 100% -> 9.5 deg. */
  float outDeg = (0.45f * u + 0.55f * u * u) * 9.5f;
  if (mag > 15.0f) {
    outDeg += constrain((mag - 15.0f) * 0.25f, 0.0f, 3.0f);
  }
  return sign * outDeg;
}

static void altholdPlanBeforeTakeoff(void)
{
  /* Neutral cold-boot baseline for ALTHOLD_MODE (Baro-only, ToF-only, and Baro+ToF),
   * strictly isolated from POSHOLD_MODE's PDCA NVS records. Starts with zero hardcoded
   * torque offsets so different hardware units never receive an opposite-sign takeoff kick,
   * while preserving refined in-session hover trim across subsequent landings. */
  if (altholdSessionTrimSeeded) {
    return;
  }
  altholdControllerSetHoverNorm(34500.0f);
  altholdAttitudeSetHoverTorqueTrim(0.0f, 0.0f, 0.0f);
  altholdSessionTrimSeeded = true;
}

static void posholdApplyOptimalStructuralDefaults(void)
{
  /* Voltage-normalized 8D structural equilibrium baseline for Tiny-Drone V1.0 + ToF/PMW3901 deck
   * (derived from N=1332 calm hover samples across 154253..155216.csv, mean Vbat_load ~ 3.51V -> vScale 1.07).
   * Eliminates cold-boot nose-heavy liftoff tilt immediately out-of-the-box with self-learning OFF. */
  const float torqueScale = constrain(posholdControllerGetVbatScale() / 1.07f, 0.80f, 1.25f);
  posholdControllerSetLearnedHoverNorm(POSHOLD_OPT_BASE_HOVER_THRUST_NORM);
  posholdEstimatorSetHoverAccBias(POSHOLD_OPT_BASE_ACC_BIAS_X, POSHOLD_OPT_BASE_ACC_BIAS_Y);
  posholdAttitudeSetHoverTorqueTrim(0.95f * torqueScale * POSHOLD_OPT_BASE_ROLL_TORQUE_TRIM,
                                    0.95f * torqueScale * POSHOLD_OPT_BASE_PITCH_TORQUE_TRIM,
                                    0.95f * torqueScale * POSHOLD_OPT_BASE_YAW_TORQUE_TRIM);
  posholdControllerSetHoverTiltTrim(0.95f * POSHOLD_OPT_BASE_ROLL_TILT_TRIM_DEG,
                                    0.95f * POSHOLD_OPT_BASE_PITCH_TILT_TRIM_DEG);
}

static void posholdPdcaApplyFallbackDefaults(void)
{
  posholdApplyOptimalStructuralDefaults();
}

static void posholdApplyCalibToLive(const poshold_nvs_cal_t *c, bool sameSessionVerified)
{
  posholdControllerSetLearnedHoverNorm(c->hoverThrustNorm);
  posholdEstimatorSetHoverAccBias(c->accBiasX, c->accBiasY);
  /* PDCA PLAN stage:
   * - Fresh cold boot from NVS (!sameSessionVerified): apply 95% directional factor so minor
   *   battery repositioning across power cycles never over-corrects while cancelling ~95% bias.
   * - Subsequent takeoffs in the same session after CHECK+ACT (sameSessionVerified): apply 100%
   *   of the newly verified baseline for exact 1:1 liftoff equilibrium. */
  const float dirGain = sameSessionVerified ? 1.00f : 0.95f;
  posholdAttitudeSetHoverTorqueTrim(dirGain * c->rollTorqueTrim,
                                    dirGain * c->pitchTorqueTrim,
                                    dirGain * c->yawTorqueTrim);
  posholdControllerSetHoverTiltTrim(dirGain * c->rollTiltTrimDeg,
                                    dirGain * c->pitchTiltTrimDeg);
}

static void posholdPdcaPlanBeforeTakeoff(void)
{
  posholdCalibEnsureLoaded();
  posholdPdcaResetCandidate();
  posholdLiveHoverTicks = 0U;
  poshold_nvs_cal_t snap;
  bool hasBase = false;
  bool sameSession = false;
  bool keepLiveRamTrim = false;
  portENTER_CRITICAL(&posholdMux);
  if (!posholdPdcaLearningEnabled && posholdLiveSessionTrimValid) {
    /* Preserve verified in-session RAM hover trim across landings on the same power cycle
     * without writing or mutating stored NVS calibration when PDCA learning switch is OFF. */
    keepLiveRamTrim = true;
  } else if (posholdNvsHasValid) {
    hasBase = true;
    snap = posholdNvsStored;
    sameSession = (posholdSessionVerifiedFlights > 0U);
  }
  portEXIT_CRITICAL(&posholdMux);
  if (keepLiveRamTrim) {
    return;
  }
  if (hasBase) {
    posholdApplyCalibToLive(&snap, sameSession);
  } else {
    posholdPdcaApplyFallbackDefaults();
  }
}

void posholdCalibEnsureLoaded(void)
{
  if (posholdCalibLoadDone) {
    return;
  }
  posholdCalibLoadDone = true;
  nvs_handle_t h;
  if (nvs_open(POSHOLD_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
    posholdPdcaApplyFallbackDefaults();
    return;
  }
  poshold_nvs_cal_t loaded;
  memset(&loaded, 0, sizeof(loaded));
  size_t sz = sizeof(loaded);
  const esp_err_t err = nvs_get_blob(h, POSHOLD_NVS_KEY, &loaded, &sz);
  nvs_close(h);
  if (err == ESP_OK && sz == sizeof(loaded) && posholdValidateCalib(&loaded)) {
    portENTER_CRITICAL(&posholdMux);
    posholdNvsStored = loaded;
    posholdNvsHasValid = true;
    posholdSessionVerifiedFlights = 0U;
    portEXIT_CRITICAL(&posholdMux);
    posholdApplyCalibToLive(&loaded, false);
    DEBUG_PRINTI("POSHOLD NVS calib loaded (flights=%lu, pdca=%d)\n",
                 (unsigned long)loaded.flightCount,
                 posholdPdcaLearningEnabled ? 1 : 0);
  } else {
    posholdPdcaApplyFallbackDefaults();
  }
}

void posholdPdcaSetLearningEnabled(bool enabled)
{
  bool prev = false;
  poshold_phase_t curPhase = POSHOLD_PHASE_GROUND;
  portENTER_CRITICAL(&posholdMux);
  prev = posholdPdcaLearningEnabled;
  posholdPdcaLearningEnabled = enabled;
  curPhase = posholdCtx.phase;
  if (!enabled) {
    posholdCalibSavePending = false;
  }
  posholdLiveSessionTrimValid = false;
  portEXIT_CRITICAL(&posholdMux);

  if (prev != enabled) {
    posholdPdcaResetCandidate();
    if (flight_mode == POSHOLD_MODE && curPhase == POSHOLD_PHASE_GROUND) {
      posholdPdcaPlanBeforeTakeoff();
    }
    DEBUG_PRINTI("POSHOLD PDCA learning %s\n", enabled ? "ENABLED" : "DISABLED (zero-prior real-time ADRC)");
  }
}

bool posholdPdcaIsLearningEnabled(void)
{
  return posholdPdcaLearningEnabled;
}

bool posholdPdcaHasStoredNvsCalib(void)
{
  return posholdNvsHasValid;
}

void posholdCalibNotifyHoverSample(void)
{
  if (posholdLiveHoverTicks < 100000U) {
    posholdLiveHoverTicks++;
    if (posholdLiveHoverTicks >= 100U) {
      posholdLiveSessionTrimValid = true;
    }
  }
  if (!posholdPdcaLearningEnabled) {
    return;
  }
  if (posholdHoverQualTicks < 100000U) {
    posholdHoverQualTicks++;
  }
}

void posholdPdcaRecordHoverSample(float hoverThrustNormSample,
                                  float rollTiltDeg,
                                  float pitchTiltDeg)
{
  if (flight_mode != POSHOLD_MODE || !posholdPdcaLearningEnabled || !posholdRuntimeIsXYLockedHover()) {
    return;
  }
  zranger2_diag_t tofDiag = {0};
  zRanger2GetDiag(&tofDiag);
  flowdeck_diag_t flowDiag = {0};
  flowdeckGetDiag(&flowDiag);
  const TickType_t nowTick = xTaskGetTickCount();
  const uint32_t tofValidAgeMs =
      (tofDiag.lastValidTick != 0U) ? T2M(nowTick - tofDiag.lastValidTick) : 9999U;
  const uint32_t flowPollAgeMs =
      (flowDiag.lastPollTick != 0U) ? T2M(nowTick - flowDiag.lastPollTick) : 9999U;
  if (!tofDiag.measurementOk || tofValidAgeMs > 120U ||
      flowPollAgeMs > 60U || flowDiag.squal < 22U ||
      fabsf(posholdStickYawRateDegS) > 0.5f) {
    return;
  }

  float rCmd = 0.0f, pCmd = 0.0f, yCmd = 0.0f;
  float accBx = 0.0f, accBy = 0.0f;
  posholdAttitudeGetHoverTorqueTrim(&rCmd, &pCmd, &yCmd);
  posholdEstimatorGetHoverAccBias(&accBx, &accBy);

  float x[POSHOLD_PDCA_DIM] = {
    hoverThrustNormSample, rCmd, pCmd, yCmd, rollTiltDeg, pitchTiltDeg, accBx, accBy
  };
  for (int i = 0; i < POSHOLD_PDCA_DIM; i++) {
    if (!isfinite(x[i])) {
      return;
    }
    x[i] = constrain(x[i], posholdPdcaMinBound[i], posholdPdcaMaxBound[i]);
  }

  portENTER_CRITICAL(&posholdMux);
  float w = 1.0f;
  if (posholdPdcaCand.cleanCount >= POSHOLD_PDCA_WARMUP_TICKS) {
    float maxRatio = 0.0f;
    for (int i = 0; i < POSHOLD_PDCA_DIM; i++) {
      const float r = fabsf(x[i] - posholdPdcaCand.mean[i]) / posholdPdcaHuberGate[i];
      if (r > maxRatio) {
        maxRatio = r;
      }
    }
    if (maxRatio > 1.0f) {
      /* Hard transient outlier (gust / tap / sensor spike): reject with 0 weight. */
      if (posholdPdcaCand.rejectedCount < 100000U) {
        posholdPdcaCand.rejectedCount++;
      }
      portEXIT_CRITICAL(&posholdMux);
      return;
    }
    if (maxRatio > 0.5f) {
      w = 0.5f / maxRatio;
    }
  }

  posholdPdcaCand.weightSum += w;
  if (posholdPdcaCand.cleanCount < 100000U) {
    posholdPdcaCand.cleanCount++;
  }
  posholdHoverQualTicks = posholdPdcaCand.cleanCount;
  const float invW = (posholdPdcaCand.weightSum > 1e-6f) ? (w / posholdPdcaCand.weightSum) : 1.0f;
  for (int i = 0; i < POSHOLD_PDCA_DIM; i++) {
    const float delta = x[i] - posholdPdcaCand.mean[i];
    posholdPdcaCand.mean[i] += invW * delta;
    posholdPdcaCand.m2[i] += w * delta * (x[i] - posholdPdcaCand.mean[i]);
  }
  portEXIT_CRITICAL(&posholdMux);
}

static void posholdPdcaCheckAndActOnLanded(void)
{
  if (!posholdPdcaLearningEnabled) {
    /* Learning switch is OFF: never alter stored baseline or NVS; reload existing baseline cleanly. */
    posholdPdcaPlanBeforeTakeoff();
    return;
  }

  poshold_pdca_cand_t cand;
  poshold_nvs_cal_t prior;
  bool hadPrior = false;

  portENTER_CRITICAL(&posholdMux);
  cand = posholdPdcaCand;
  hadPrior = posholdNvsHasValid;
  if (hadPrior) {
    prior = posholdNvsStored;
  }
  memset(&posholdPdcaCand, 0, sizeof(posholdPdcaCand));
  posholdHoverQualTicks = 0U;
  portEXIT_CRITICAL(&posholdMux);

  /* PDCA CHECK stage: require sufficient quiet samples, low outlier fraction, and tight variance. */
  bool checkPassed =
      (cand.cleanCount >= POSHOLD_MIN_QUAL_HOVER_TICKS) &&
      (cand.weightSum >= 150.0f) &&
      (cand.cleanCount >= 2U * cand.rejectedCount);
  if (checkPassed) {
    for (int i = 0; i < POSHOLD_PDCA_DIM; i++) {
      const float var = fmaxf(0.0f, cand.m2[i] / cand.weightSum);
      const float stdVal = sqrtf(var);
      if (!isfinite(cand.mean[i]) || !isfinite(stdVal) || stdVal > posholdPdcaMaxStd[i]) {
        checkPassed = false;
        break;
      }
    }
  }

  if (!checkPassed) {
    /* Abnormal / brief / turbulent flight: discard candidate and roll back live state to baseline. */
    if (hadPrior) {
      posholdApplyCalibToLive(&prior, posholdSessionVerifiedFlights > 0U);
    } else {
      posholdPdcaApplyFallbackDefaults();
    }
    DEBUG_PRINTI("POSHOLD PDCA CHECK skipped (clean=%lu, rej=%lu)\n",
                 (unsigned long)cand.cleanCount, (unsigned long)cand.rejectedCount);
    return;
  }

  /* PDCA ACT stage: bounded Huber step-size fusion + immediate RAM commit + background NVS queue. */
  float oldVec[POSHOLD_PDCA_DIM] = {0};
  if (hadPrior) {
    oldVec[0] = prior.hoverThrustNorm;
    oldVec[1] = prior.rollTorqueTrim;
    oldVec[2] = prior.pitchTorqueTrim;
    oldVec[3] = prior.yawTorqueTrim;
    oldVec[4] = prior.rollTiltTrimDeg;
    oldVec[5] = prior.pitchTiltTrimDeg;
    oldVec[6] = prior.accBiasX;
    oldVec[7] = prior.accBiasY;
  }

  float newVec[POSHOLD_PDCA_DIM];
  const float alpha = (!hadPrior) ? 1.0f : ((prior.flightCount <= 1U) ? 0.65f : 0.50f);
  for (int i = 0; i < POSHOLD_PDCA_DIM; i++) {
    if (!hadPrior) {
      newVec[i] = constrain(cand.mean[i], posholdPdcaMinBound[i], posholdPdcaMaxBound[i]);
    } else {
      const float step = constrain(cand.mean[i] - oldVec[i],
                                   -posholdPdcaMaxStep[i], posholdPdcaMaxStep[i]);
      newVec[i] = constrain(oldVec[i] + alpha * step,
                            posholdPdcaMinBound[i], posholdPdcaMaxBound[i]);
    }
  }

  poshold_nvs_cal_t nextCal;
  memset(&nextCal, 0, sizeof(nextCal));
  nextCal.magic = POSHOLD_NVS_MAGIC;
  nextCal.version = POSHOLD_NVS_VERSION;
  nextCal.flightCount = hadPrior ? (prior.flightCount + 1U) : 1U;
  nextCal.hoverThrustNorm  = newVec[0];
  nextCal.rollTorqueTrim   = newVec[1];
  nextCal.pitchTorqueTrim  = newVec[2];
  nextCal.yawTorqueTrim    = newVec[3];
  nextCal.rollTiltTrimDeg  = newVec[4];
  nextCal.pitchTiltTrimDeg = newVec[5];
  nextCal.accBiasX         = newVec[6];
  nextCal.accBiasY         = newVec[7];
  nextCal.crc32 = posholdCalcCrc32((const uint8_t *)&nextCal,
                                   offsetof(poshold_nvs_cal_t, crc32));
  if (!posholdValidateCalib(&nextCal)) {
    return;
  }

  const bool meaningfullyChanged =
      !hadPrior ||
      fabsf(nextCal.hoverThrustNorm - prior.hoverThrustNorm) > 80.0f ||
      fabsf(nextCal.rollTorqueTrim - prior.rollTorqueTrim) > 65.0f ||
      fabsf(nextCal.pitchTorqueTrim - prior.pitchTorqueTrim) > 65.0f ||
      fabsf(nextCal.yawTorqueTrim - prior.yawTorqueTrim) > 65.0f ||
      fabsf(nextCal.rollTiltTrimDeg - prior.rollTiltTrimDeg) > 0.03f ||
      fabsf(nextCal.pitchTiltTrimDeg - prior.pitchTiltTrimDeg) > 0.03f ||
      fabsf(nextCal.accBiasX - prior.accBiasX) > 0.010f ||
      fabsf(nextCal.accBiasY - prior.accBiasY) > 0.010f;

  portENTER_CRITICAL(&posholdMux);
  posholdNvsStored = nextCal;
  posholdNvsHasValid = true;
  posholdSessionVerifiedFlights++;
  if (meaningfullyChanged) {
    posholdNvsPending = nextCal;
    posholdCalibSavePending = true;
  }
  portEXIT_CRITICAL(&posholdMux);

  /* Immediately seed RAM for the very next takeoff in this session (100% verified baseline). */
  posholdApplyCalibToLive(&nextCal, true);
}

void posholdCalibServiceBackground(void)
{
  if (flight_mode == ALTHOLD_MODE && posholdCtx.phase == POSHOLD_PHASE_GROUND) {
    altholdPlanBeforeTakeoff();
    return;
  }
  if (flight_mode != POSHOLD_MODE || posholdCtx.phase != POSHOLD_PHASE_GROUND) {
    return;
  }
  posholdCalibEnsureLoaded();
  if (!posholdCalibSavePending) {
    return;
  }
  poshold_nvs_cal_t toSave;
  portENTER_CRITICAL(&posholdMux);
  if (!posholdCalibSavePending || posholdCtx.phase != POSHOLD_PHASE_GROUND) {
    portEXIT_CRITICAL(&posholdMux);
    return;
  }
  toSave = posholdNvsPending;
  posholdCalibSavePending = false;
  portEXIT_CRITICAL(&posholdMux);

  if (!posholdValidateCalib(&toSave)) {
    return;
  }
  nvs_handle_t h;
  if (nvs_open(POSHOLD_NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
    esp_err_t err = nvs_set_blob(h, POSHOLD_NVS_KEY, &toSave, sizeof(toSave));
    if (err == ESP_OK) {
      err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK) {
      portENTER_CRITICAL(&posholdMux);
      posholdNvsStored = toSave;
      posholdNvsHasValid = true;
      portEXIT_CRITICAL(&posholdMux);
      DEBUG_PRINTI("POSHOLD NVS calib saved (flights=%lu, Tnorm=%.0f, R=%.0f, P=%.0f, Y=%.0f)\n",
                   (unsigned long)toSave.flightCount,
                   (double)toSave.hoverThrustNorm,
                   (double)toSave.rollTorqueTrim,
                   (double)toSave.pitchTorqueTrim,
                   (double)toSave.yawTorqueTrim);
    }
  }
}

static uint16_t clampAgeMs(uint32_t ageMs)
{
  return (ageMs > 9999U) ? 9999U : (uint16_t)ageMs;
}

static inline bool isAssistedFlightMode(void)
{
  return (flight_mode == POSHOLD_MODE || flight_mode == ALTHOLD_MODE);
}

static inline bool isUniversalCheckMode(void)
{
  return (flight_mode == POSHOLD_MODE ||
          flight_mode == ALTHOLD_MODE ||
          flight_mode == STABILIZE_MODE);
}

/* ============================================================================
 * 1.56 s Ground Single-Motor Sequential Vibration & Loaded-Sag Self-Check
 *
 * Timeline inside POSHOLD_CMD_ARM_IDLE (6.5 s total):
 *   [0 .. 120 ms)    : Baseline resting IMU 1 kHz pre-LPF noise floor & Vbat0
 *   [120 .. 480 ms)  : M1(右前B) 300 ms @ 15500 PWM (sample [180..420 ms)) + 60 ms settle
 *   [480 .. 840 ms)  : M2(右后A) 300 ms @ 15500 PWM (sample [540..780 ms)) + 60 ms settle
 *   [840 .. 1200 ms) : M3(左后B) 300 ms @ 15500 PWM (sample [900..1140 ms)) + 60 ms settle
 *   [1200 .. 1560 ms): M4(左前A) 300 ms @ 15500 PWM (sample [1260..1500 ms)) + 60 ms settle
 *   [1560 .. 6500 ms): All 4 motors synchronized idle (45 ms kickoff + 7800 PWM)
 * ============================================================================ */
#define MC_BASE_MS         120U
#define MC_SLOT_MS         360U
#define MC_SPIN_ON_MS      300U
#define MC_SKIP_SPINUP_MS   60U
#define MC_TOTAL_MS       (MC_BASE_MS + 4U * MC_SLOT_MS) /* 1560 ms */
#define MC_TEST_PWM       15500U

typedef struct {
  uint8_t  seq;
  uint8_t  state;
  uint8_t  activeMotor;
  uint8_t  flags;
  uint16_t vibMg[4];
  uint16_t sagMv[4];
  uint32_t lastArmedStartMs;
  uint32_t lastPreLpfSeq;
  bool     hpInited;
  Axis3f   accLp;
  Axis3f   gyroLp;
  float    baseEnergySum;
  uint32_t baseCount;
  float    vbatBaseSum;
  uint32_t vbatBaseCount;
  float    slotEnergySum[4];
  uint32_t slotCount[4];
  float    slotMinVbat[4];
} motor_check_ctx_t;

static motor_check_ctx_t mcCtx = {0};

static float medianOf4Float(float a, float b, float c, float d)
{
  float v[4] = {a, b, c, d};
  for (int i = 0; i < 3; i++) {
    for (int j = i + 1; j < 4; j++) {
      if (v[j] < v[i]) {
        float t = v[i];
        v[i] = v[j];
        v[j] = t;
      }
    }
  }
  return 0.5f * (v[1] + v[2]);
}

static void motorCheckResetAll(void)
{
  memset(&mcCtx, 0, sizeof(mcCtx));
}

static void motorCheckStartNewRun(uint32_t armedStartMs)
{
  mcCtx.lastArmedStartMs = (armedStartMs != 0U) ? armedStartMs : 1U;
  mcCtx.state = (uint8_t)MOTOR_CHECK_STATE_RUNNING;
  mcCtx.activeMotor = 0U;
  mcCtx.flags = 0U;
  mcCtx.hpInited = false;
  mcCtx.baseEnergySum = 0.0f;
  mcCtx.baseCount = 0U;
  mcCtx.vbatBaseSum = 0.0f;
  mcCtx.vbatBaseCount = 0U;
  for (int i = 0; i < 4; i++) {
    mcCtx.vibMg[i] = 0U;
    mcCtx.sagMv[i] = 0U;
    mcCtx.slotEnergySum[i] = 0.0f;
    mcCtx.slotCount[i] = 0U;
    mcCtx.slotMinVbat[i] = 99.0f;
  }
}

static void motorCheckFinalizeLocked(void)
{
  const float baseMeanSq =
      (mcCtx.baseCount > 8U) ? (mcCtx.baseEnergySum / (float)mcCtx.baseCount) : 0.0f;
  const float vbat0 =
      (mcCtx.vbatBaseCount > 0U) ? (mcCtx.vbatBaseSum / (float)mcCtx.vbatBaseCount)
                                 : pmGetBatteryVoltage();
  float vibArr[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  float sagArr[4] = {0.0f, 0.0f, 0.0f, 0.0f};

  for (int i = 0; i < 4; i++) {
    float meanSq = (mcCtx.slotCount[i] > 12U)
                       ? (mcCtx.slotEnergySum[i] / (float)mcCtx.slotCount[i])
                       : baseMeanSq;
    float netSq = meanSq - baseMeanSq;
    if (!isfinite(netSq) || netSq < 0.0f) {
      netSq = 0.0f;
    }
    float rmsMg = sqrtf(netSq) * 1000.0f;
    if (!isfinite(rmsMg) || rmsMg < 0.0f) rmsMg = 0.0f;
    if (rmsMg > 9999.0f) rmsMg = 9999.0f;
    vibArr[i] = rmsMg;
    mcCtx.vibMg[i] = (uint16_t)(rmsMg + 0.5f);

    float sagMv = 0.0f;
    if (isfinite(vbat0) && vbat0 > 2.5f && mcCtx.slotMinVbat[i] < 10.0f) {
      sagMv = (vbat0 - mcCtx.slotMinVbat[i]) * 1000.0f;
      if (!isfinite(sagMv) || sagMv < 0.0f) sagMv = 0.0f;
      if (sagMv > 2500.0f) sagMv = 2500.0f;
    }
    sagArr[i] = sagMv;
    mcCtx.sagMv[i] = (uint16_t)(sagMv + 0.5f);
  }

  const float medVib = medianOf4Float(vibArr[0], vibArr[1], vibArr[2], vibArr[3]);
  const float medSag = medianOf4Float(sagArr[0], sagArr[1], sagArr[2], sagArr[3]);
  uint8_t flags = 0U;
  for (int i = 0; i < 4; i++) {
    uint8_t mFlag = 0U;
    const bool sagOpenNoSpin =
        (medSag >= 70.0f) && (sagArr[i] <= (0.25f * medSag)) && (vibArr[i] < 120.0f);
    const bool sagLockedRotor =
        (medSag >= 45.0f) && (sagArr[i] >= (2.35f * medSag + 55.0f)) &&
        (sagArr[i] >= 170.0f) && (vibArr[i] < (0.45f * medVib));
    const bool sagHeavyLoad =
        (medSag >= 45.0f) && (sagArr[i] >= (2.05f * medSag + 40.0f)) && (sagArr[i] >= 140.0f);
    const bool vibOutlier =
        (vibArr[i] >= 340.0f && vibArr[i] >= (1.75f * medVib + 95.0f)) ||
        (vibArr[i] >= 680.0f);
    if (sagOpenNoSpin || sagLockedRotor) {
      mFlag = 3U;
    } else if (sagHeavyLoad) {
      mFlag = 2U;
    } else if (vibOutlier) {
      mFlag = 1U;
    }
    flags |= (uint8_t)((mFlag & 0x03U) << (2 * i));
  }
  mcCtx.flags = flags;
  mcCtx.activeMotor = 0U;
  mcCtx.state = (uint8_t)MOTOR_CHECK_STATE_DONE;
  mcCtx.seq = (uint8_t)((mcCtx.seq + 1U) == 0U ? 1U : (mcCtx.seq + 1U));
}

static void motorCheckAbortRunningLocked(void)
{
  if (mcCtx.state == (uint8_t)MOTOR_CHECK_STATE_RUNNING) {
    mcCtx.state = (uint8_t)MOTOR_CHECK_STATE_IDLE;
    mcCtx.activeMotor = 0U;
  }
}

bool posholdRuntimeIsMotorCheckRunning(void)
{
  bool running = false;
  portENTER_CRITICAL(&posholdMux);
  running = isUniversalCheckMode() &&
            (posholdCtx.phase == POSHOLD_PHASE_GROUND) &&
            posholdCtx.armedIdleActive &&
            posholdCtx.propTestActive;
  portEXIT_CRITICAL(&posholdMux);
  return running;
}

bool posholdRuntimeGetMotorCheckOverride(uint16_t motorOut[4])
{
  if (!motorOut) {
    return false;
  }
  Axis3f preAcc = {0};
  Axis3f preGyro = {0};
  uint32_t preSeq = 0U;
  const bool hasPreSample = sensorsGetLatestPreLpfSample(&preAcc, &preGyro, &preSeq);
  const float curVbat = pmGetBatteryVoltage();
  const uint32_t nowMs = T2M(xTaskGetTickCount());

  bool overrideActive = false;
  portENTER_CRITICAL(&posholdMux);
  const bool armCheckNow =
      isUniversalCheckMode() &&
      (posholdCtx.phase == POSHOLD_PHASE_GROUND) &&
      posholdCtx.armedIdleActive;

  if (!armCheckNow) {
    motorCheckAbortRunningLocked();
    portEXIT_CRITICAL(&posholdMux);
    return false;
  }

  const uint32_t startTag = (posholdCtx.armedIdleStartMs != 0U) ? posholdCtx.armedIdleStartMs : 1U;
  if (mcCtx.lastArmedStartMs != startTag) {
    motorCheckStartNewRun(startTag);
  }

  const uint32_t elapsed =
      (nowMs >= posholdCtx.armedIdleStartMs) ? (nowMs - posholdCtx.armedIdleStartMs) : 0U;

  float instEnergySq = 0.0f;
  bool freshImu = false;
  if (hasPreSample && preSeq != mcCtx.lastPreLpfSeq &&
      isfinite(preAcc.x) && isfinite(preAcc.y) && isfinite(preAcc.z) &&
      isfinite(preGyro.x) && isfinite(preGyro.y) && isfinite(preGyro.z)) {
    mcCtx.lastPreLpfSeq = preSeq;
    freshImu = true;
    if (!mcCtx.hpInited) {
      mcCtx.accLp = preAcc;
      mcCtx.gyroLp = preGyro;
      mcCtx.hpInited = true;
    } else {
      /* ~45 Hz 1-pole high-pass @ 500-1000 Hz call rate isolates 150-400 Hz rotor imbalance. */
      const float lpAlpha = 0.24f;
      mcCtx.accLp.x += lpAlpha * (preAcc.x - mcCtx.accLp.x);
      mcCtx.accLp.y += lpAlpha * (preAcc.y - mcCtx.accLp.y);
      mcCtx.accLp.z += lpAlpha * (preAcc.z - mcCtx.accLp.z);
      mcCtx.gyroLp.x += lpAlpha * (preGyro.x - mcCtx.gyroLp.x);
      mcCtx.gyroLp.y += lpAlpha * (preGyro.y - mcCtx.gyroLp.y);
      mcCtx.gyroLp.z += lpAlpha * (preGyro.z - mcCtx.gyroLp.z);
      const float hAx = preAcc.x - mcCtx.accLp.x;
      const float hAy = preAcc.y - mcCtx.accLp.y;
      const float hAz = preAcc.z - mcCtx.accLp.z;
      const float hGx = (preGyro.x - mcCtx.gyroLp.x) * 0.0032f;
      const float hGy = (preGyro.y - mcCtx.gyroLp.y) * 0.0032f;
      instEnergySq = (hAx * hAx + hAy * hAy + hAz * hAz) + (hGx * hGx + hGy * hGy);
    }
  }

  if (elapsed < MC_TOTAL_MS) {
    posholdCtx.propTestActive = true;
    motorOut[0] = 0U;
    motorOut[1] = 0U;
    motorOut[2] = 0U;
    motorOut[3] = 0U;
    if (elapsed < MC_BASE_MS) {
      mcCtx.activeMotor = 0U;
      if (freshImu && elapsed >= 20U) {
        mcCtx.baseEnergySum += instEnergySq;
        mcCtx.baseCount++;
      }
      if (isfinite(curVbat) && curVbat > 2.5f) {
        mcCtx.vbatBaseSum += curVbat;
        mcCtx.vbatBaseCount++;
      }
    } else {
      const uint32_t rel = elapsed - MC_BASE_MS;
      const uint32_t idx = rel / MC_SLOT_MS;
      const uint32_t inSlot = rel % MC_SLOT_MS;
      if (idx < 4U) {
        if (inSlot < MC_SPIN_ON_MS) {
          motorOut[idx] = motorsIsActivationLocked() ? 0U : MC_TEST_PWM;
          mcCtx.activeMotor = (uint8_t)(idx + 1U);
          if (inSlot >= MC_SKIP_SPINUP_MS) {
            if (freshImu) {
              mcCtx.slotEnergySum[idx] += instEnergySq;
              mcCtx.slotCount[idx]++;
            }
            if (isfinite(curVbat) && curVbat > 2.0f && curVbat < mcCtx.slotMinVbat[idx]) {
              mcCtx.slotMinVbat[idx] = curVbat;
            }
          }
        } else {
          mcCtx.activeMotor = 0U;
        }
      }
    }
    overrideActive = true;
  } else {
    posholdCtx.propTestActive = false;
    if (mcCtx.state == (uint8_t)MOTOR_CHECK_STATE_RUNNING) {
      motorCheckFinalizeLocked();
    }
    overrideActive = false;
  }
  portEXIT_CRITICAL(&posholdMux);
  return overrideActive;
}

void posholdRuntimeGetMotorCheckResult(motor_check_result_t *out)
{
  if (!out) {
    return;
  }
  portENTER_CRITICAL(&posholdMux);
  out->seq = mcCtx.seq;
  out->state = mcCtx.state;
  out->activeMotor = mcCtx.activeMotor;
  out->flags = mcCtx.flags;
  for (int i = 0; i < 4; i++) {
    out->vibMg[i] = mcCtx.vibMg[i];
    out->sagMv[i] = mcCtx.sagMv[i];
  }
  portEXIT_CRITICAL(&posholdMux);
}

void posholdRuntimeReset(void)
{
  portENTER_CRITICAL(&posholdMux);
  posholdStateInit(&posholdCtx);
  posholdPendingCmd = POSHOLD_CMD_NONE;
  posholdStickClimbNorm = 0.0f;
  posholdStickBodyVxNorm = 0.0f;
  posholdStickBodyVyNorm = 0.0f;
  posholdStickYawRateDegS = 0.0f;
  altholdStickRollDeg = 0.0f;
  altholdStickPitchDeg = 0.0f;
  altholdStickCarefree = false;
  memset(&posholdLatestSample, 0, sizeof(posholdLatestSample));
  posholdLogHead = 0U;
  posholdLogCount = 0U;
  posholdLastLogMs = 0U;
  posholdLastLoggedPhase = 0xFFU;
  posholdLastLoggedReason = 0xFFU;
  motorCheckResetAll();
  portEXIT_CRITICAL(&posholdMux);
}

bool posholdRuntimeRequestCommand(poshold_cmd_t cmd)
{
  if (!isAssistedFlightMode()) {
    if (flight_mode == STABILIZE_MODE &&
        (cmd == POSHOLD_CMD_ARM_IDLE ||
         cmd == POSHOLD_CMD_ESTOP ||
         cmd == POSHOLD_CMD_CLEAR_ESTOP)) {
      /* Allowed in STABILIZE_MODE for universal ground motor check & ESTOP. */
    } else {
      return false;
    }
  }
  if ((cmd == POSHOLD_CMD_ARM_IDLE || cmd == POSHOLD_CMD_TAKEOFF) &&
      !sensorsAreCalibrated()) {
    const uint32_t nowMs = T2M(xTaskGetTickCount());
    const float vbatNow = pmGetBatteryVoltage();
    portENTER_CRITICAL(&posholdMux);
    posholdCtx.reason = POSHOLD_REASON_IMU_NOT_CALIBRATED;
    posholdPendingCmd = POSHOLD_CMD_NONE;
    posholdLatestSample.uptimeMs = nowMs;
    posholdLatestSample.flightMode = (uint8_t)flight_mode;
    posholdLatestSample.phase = (uint8_t)POSHOLD_PHASE_GROUND;
    posholdLatestSample.reason = (uint8_t)POSHOLD_REASON_IMU_NOT_CALIBRATED;
    posholdLatestSample.batteryV = vbatNow;
    portEXIT_CRITICAL(&posholdMux);
    return true;
  }
  portENTER_CRITICAL(&posholdMux);
  if (cmd == POSHOLD_CMD_ESTOP || posholdPendingCmd != POSHOLD_CMD_ESTOP) {
    posholdPendingCmd = cmd;
  }
  portEXIT_CRITICAL(&posholdMux);
  return true;
}

bool posholdRuntimeIsSpinupActive(void)
{
  if (flight_mode == STABILIZE_MODE) {
    return (posholdCtx.phase == POSHOLD_PHASE_GROUND) &&
           (posholdCtx.propTestActive || posholdCtx.armedIdleActive);
  }
  return isAssistedFlightMode() &&
         (posholdCtx.spinupActive || posholdCtx.propTestActive || posholdCtx.armedIdleActive);
}

bool posholdRuntimeIsTakeoffActive(void)
{
  return isAssistedFlightMode() &&
         posholdCtx.phase == POSHOLD_PHASE_TAKEOFF;
}

bool posholdRuntimeIsTakeoffUnweighted(void)
{
  return isAssistedFlightMode() &&
         posholdCtx.phase == POSHOLD_PHASE_TAKEOFF &&
         posholdCtx.takeoffUnweighted;
}

bool posholdRuntimeIsTakeoffFlowReady(void)
{
  return flight_mode == POSHOLD_MODE &&
         posholdCtx.phase == POSHOLD_PHASE_TAKEOFF &&
         posholdCtx.xyLocked;
}

bool posholdRuntimeIsLandingProtectionActive(void)
{
  return isAssistedFlightMode() && posholdCtx.landingProtection;
}

bool posholdRuntimeIsTouchdownSpoolActive(void)
{
  return isAssistedFlightMode() && posholdCtx.landingProtection &&
         posholdCtx.touchdownSpoolActive;
}

bool posholdRuntimeIsXYLockedHover(void)
{
  if (flight_mode != POSHOLD_MODE ||
      posholdCtx.phase != POSHOLD_PHASE_HOVER ||
      !posholdCtx.xyLocked || posholdCtx.xyMoving) {
    return false;
  }
  const uint32_t nowMs = T2M(xTaskGetTickCount());
  return (nowMs >= posholdCtx.xyLockStartMs) &&
         ((nowMs - posholdCtx.xyLockStartMs) >= 1200U);
}

bool posholdRuntimeIsXYStickActive(void)
{
  return flight_mode == POSHOLD_MODE &&
         posholdCtx.phase == POSHOLD_PHASE_HOVER &&
         posholdCtx.xyMoving && !posholdCtx.xyBraking;
}

bool posholdRuntimeIsXYMovingOrBraking(void)
{
  return flight_mode == POSHOLD_MODE &&
         posholdCtx.phase == POSHOLD_PHASE_HOVER &&
         posholdCtx.xyMoving;
}

poshold_phase_t posholdRuntimeGetPhase(void)
{
  return posholdCtx.phase;
}

poshold_reason_t posholdRuntimeGetReason(void)
{
  return posholdCtx.reason;
}

float posholdRuntimeGetTargetZ(void)
{
  return posholdCtx.targetZ;
}

uint32_t posholdRuntimeGetArmedIdleRemainMs(void)
{
  uint32_t rem = 0U;
  portENTER_CRITICAL(&posholdMux);
  if (isUniversalCheckMode() &&
      posholdCtx.phase == POSHOLD_PHASE_GROUND &&
      posholdCtx.armedIdleActive) {
    rem = posholdCtx.armedIdleRemainMs;
  }
  portEXIT_CRITICAL(&posholdMux);
  return rem;
}

void posholdRuntimeReportPropMotorFault(void)
{
  if (!isAssistedFlightMode()) {
    return;
  }
  const uint32_t nowMs = T2M(xTaskGetTickCount());
  portENTER_CRITICAL(&posholdMux);
  posholdCtx.phase = POSHOLD_PHASE_ESTOP;
  posholdCtx.reason = POSHOLD_REASON_PROP_MOTOR_FAULT;
  posholdCtx.phaseStartMs = nowMs;
  posholdCtx.spinupActive = false;
  posholdCtx.armedIdleActive = false;
  posholdCtx.propTestActive = false;
  posholdCtx.armedIdleStartMs = 0U;
  posholdCtx.armedIdleRemainMs = 0U;
  posholdCtx.propTestSpinMs = 0U;
  posholdCtx.pendingArmIdleUntilMs = 0U;
  posholdCtx.pendingTakeoffUntilMs = 0U;
  posholdCtx.highThrustNoLiftStartMs = 0U;
  posholdCtx.landingProtection = false;
  posholdCtx.touchdownSpoolActive = false;
  posholdCtx.landingVelModeLatch = false;
  posholdCtx.takeoffUnweighted = false;
  posholdCtx.xyLocked = false;
  posholdCtx.xyMoving = false;
  posholdCtx.xyBraking = false;
  posholdCtx.xyLockStartMs = 0U;
  posholdCtx.cmdVxBody = 0.0f;
  posholdCtx.cmdVyBody = 0.0f;
  posholdPendingCmd = POSHOLD_CMD_NONE;
  posholdLatestSample.phase = (uint8_t)POSHOLD_PHASE_ESTOP;
  posholdLatestSample.reason = (uint8_t)POSHOLD_REASON_PROP_MOTOR_FAULT;
  portEXIT_CRITICAL(&posholdMux);

  posholdPdcaResetCandidate();
  posholdLiveSessionTrimValid = false;
  altholdSessionTrimSeeded = false;
  posholdLiveHoverTicks = 0U;
  posholdCalibSavePending = false;
}

void posholdRuntimeGetLatestSample(poshold_log_sample_t *out)
{
  if (!out) {
    return;
  }
  const bool imuCalib = sensorsAreCalibrated();
  const uint32_t nowMs = T2M(xTaskGetTickCount());
  const float vbatNow = pmGetBatteryVoltage();
  portENTER_CRITICAL(&posholdMux);
  if (imuCalib && posholdLatestSample.reason == (uint8_t)POSHOLD_REASON_IMU_NOT_CALIBRATED) {
    posholdLatestSample.reason = (uint8_t)POSHOLD_REASON_NONE;
    if (posholdCtx.reason == POSHOLD_REASON_IMU_NOT_CALIBRATED) {
      posholdCtx.reason = POSHOLD_REASON_NONE;
    }
  }
  *out = posholdLatestSample;
  if (!imuCalib) {
    out->uptimeMs = nowMs;
    out->flightMode = (uint8_t)flight_mode;
    out->batteryV = vbatNow;
  }
  portEXIT_CRITICAL(&posholdMux);
}

uint32_t posholdRuntimeGetRingLogCount(void)
{
  uint32_t count;
  portENTER_CRITICAL(&posholdMux);
  count = posholdLogCount;
  portEXIT_CRITICAL(&posholdMux);
  return count;
}

bool posholdRuntimeGetRingLogEntry(uint32_t indexFromOldest, poshold_log_sample_t *out)
{
  if (!out) {
    return false;
  }
  bool ok = false;
  portENTER_CRITICAL(&posholdMux);
  if (indexFromOldest < posholdLogCount) {
    uint32_t start = (posholdLogHead + POSHOLD_LOG_CAPACITY - posholdLogCount) %
                     POSHOLD_LOG_CAPACITY;
    uint32_t slot = (start + indexFromOldest) % POSHOLD_LOG_CAPACITY;
    *out = posholdLogRing[slot];
    ok = true;
  }
  portEXIT_CRITICAL(&posholdMux);
  return ok;
}

/**
 * Set flight mode deponds on the present sensors
 *
 * @param mode flight mode num
 */
void setCommandermode(FlightMode mode){
#ifdef CONFIG_ENABLE_COMMAND_MODE_SET
  switch (mode) {
  case ALTHOLD_MODE:
    altHoldMode = true;
    posHoldMode = false;
    posSetMode = false;
    altHoldTakeoffReady = false;
    altHoldTakeoffActive = false;
    landing = false;
    altHoldTakeoffStartTick = 0;
    registerRequiredEstimator(complementaryEstimator);
    break;
  case POSHOLD_MODE:
    altHoldMode = true;
    posHoldMode = true;
    posSetMode = false;
    altHoldTakeoffReady = false;
    altHoldTakeoffActive = false;
    landing = false;
    altHoldTakeoffStartTick = 0;
    registerRequiredEstimator(kalmanEstimator); 
    break;
  case POSSET_MODE:
    altHoldMode = false;
    posHoldMode = false;
    posSetMode = true;
    altHoldTakeoffReady = false;
    altHoldTakeoffActive = false;
    landing = false;
    altHoldTakeoffStartTick = 0;
    registerRequiredEstimator(kalmanEstimator); 
    break;
  default:
    altHoldMode = false;
    posHoldMode = false;
    posSetMode = false;
    altHoldTakeoffReady = false;
    altHoldTakeoffActive = false;
    landing = false;
    altHoldTakeoffStartTick = 0;
    registerRequiredEstimator(complementaryEstimator);   
    break;
  }
  DEBUG_PRINTI("FlightMode = %d",mode);
#else
  DEBUG_PRINTI("set FlightMode disable");
#endif
  flight_mode = mode;
  altHoldHoverActive = false;
  altHoldLandingConditionStartTick = 0;
  altHoldLandingCountdownStartTick = 0;
  altHoldRelativeResetPending = false;
  altHoldRelativeResetStartTick = 0;
  altHoldRelativeStableStartTick = 0;
  positionControllerSetVerticalLandingProtection(false);
  positionControllerSetVerticalDescentThrustLimit(false);
  positionControllerSetPosHoldLanding(false, false);
  posholdRuntimeReset();
}

uint8_t get_flight_mode(void)
{
  return flight_mode;
}

bool crtpCommanderConsumeLowBatteryAlarmRequest(void)
{
  if (!lowBatteryAlarmRequested) {
    return false;
  }

  lowBatteryAlarmRequested = false;
  return true;
}

bool crtpCommanderConsumeTumbleAlarmRequest(void)
{
  if (!tumbleAlarmRequested) {
    return false;
  }

  tumbleAlarmRequested = false;
  return true;
}

static void updateActivationThrottle(uint16_t rawThrust)
{
  /* Assisted modes use a centered stick: neutral must not sound an alarm. */
  const bool raised = altHoldMode ?
      rawThrust > ALT_HOLD_THRUST_CENTER + ALT_HOLD_THRUST_DEADZONE :
      rawThrust >= MIN_THRUST;
  const TickType_t now = xTaskGetTickCount();
  portENTER_CRITICAL(&activationAlarmMux);
  activationThrottleLastTick = now;
  if (!motorsIsActivationLocked() || !raised) {
    activationAlarmIssuedForStick = false;
    activationAlarmRequested = false;
  } else if (!activationAlarmIssuedForStick) {
    activationAlarmRequested = true;
    activationAlarmIssuedForStick = true;
  }
  portEXIT_CRITICAL(&activationAlarmMux);
}

bool crtpCommanderConsumeActivationAlarmRequest(void)
{
  const TickType_t now = xTaskGetTickCount();
  bool play = false;
  portENTER_CRITICAL(&activationAlarmMux);
  /* Drop stale requests after control packets stop arriving. */
  if (!motorsIsActivationLocked() ||
      now - activationThrottleLastTick > pdMS_TO_TICKS(500)) {
    activationAlarmRequested = false;
    activationAlarmIssuedForStick = false;
  } else if (activationAlarmRequested &&
             (!activationAlarmPlayed || now - activationAlarmLastTick >= pdMS_TO_TICKS(2000))) {
    activationAlarmRequested = false;
    activationAlarmPlayed = true;
    activationAlarmLastTick = now;
    play = true;
  }
  portEXIT_CRITICAL(&activationAlarmMux);
  return play;
}

FlightMode crtpCommanderRpytGetFlightTelemetry(float *relativeHeightM)
{
  if (relativeHeightM == NULL) {
    return flight_mode;
  }

  *relativeHeightM = 0.0f;

  float relativeHeight = 0.0f;
  if (flight_mode == POSHOLD_MODE) {
    float posZ = 0.0f;
    portENTER_CRITICAL(&posholdMux);
    posZ = posholdLatestSample.estZ;
    portEXIT_CRITICAL(&posholdMux);
    if (isfinite(posZ)) {
      *relativeHeightM = posZ;
    }
    return flight_mode;
  }

  /* Report fused relative height first (works across Baro+ToF, ToF-only, and Baro-only),
   * falling back to filtered raw barometer relative height if Kalman is not yet active. */
  const bool heightValid =
      positionEstimatorAltitudeGetRelativeHeight(&relativeHeight) ||
      positionEstimatorAltitudeGetFilteredBaroRelative(&relativeHeight);
  if (heightValid && isfinite(relativeHeight)) {
    *relativeHeightM = relativeHeight;
  }

  return flight_mode;
}

bool crtpCommanderRpytIsAltitudeHoldActive(void)
{
  return (flight_mode == ALTHOLD_MODE || flight_mode == POSHOLD_MODE) && altHoldHoverActive;
}

/**
 * Rotate Yaw so that the Crazyflie will change what is considered front.
 *
 * @param yawRad Amount of radians to rotate yaw.
 */
static void rotateYaw(setpoint_t *setpoint, float yawRad)
{
  float cosy = cosf(yawRad);
  float siny = sinf(yawRad);
  float originalRoll = setpoint->attitude.roll;
  float originalPitch = setpoint->attitude.pitch;

  setpoint->attitude.roll = originalRoll * cosy - originalPitch * siny;
  setpoint->attitude.pitch = originalPitch * cosy + originalRoll * siny;
}

/**
 * Update Yaw according to current setting
 */
void crtpCommanderRpytApplyYawMode(setpoint_t *setpoint, const state_t *state)
{
  if (flight_mode == POSHOLD_MODE || flight_mode == ALTHOLD_MODE) {
    const bool isPosHoldNow = (flight_mode == POSHOLD_MODE);
    const TickType_t nowTick = xTaskGetTickCount();
    const uint32_t nowMs = T2M(nowTick);

    zranger2_diag_t tofDiag = {0};
    zRanger2GetDiag(&tofDiag);
    flowdeck_diag_t flowDiag = {0};
    flowdeckGetDiag(&flowDiag);

    const uint32_t tofPollAgeMs = (tofDiag.lastPollTick != 0U) ? T2M(nowTick - tofDiag.lastPollTick) : 9999U;
    const uint32_t tofValidAgeMs = (tofDiag.lastValidTick != 0U) ? T2M(nowTick - tofDiag.lastValidTick) : 9999U;
    uint32_t tofEkfAgeMs = 9999U;
    if (isPosHoldNow) {
      const uint32_t lastEkfTofTick = estimatorKalmanGetLastTofTick();
      tofEkfAgeMs = (lastEkfTofTick != 0U) ? T2M(nowTick - lastEkfTofTick) : 9999U;
    } else {
      const bool nearFieldValid =
          tofDiag.measurementOk && tofDiag.rawRangeMm >= -60 && tofDiag.rawRangeMm <= 60;
      tofEkfAgeMs = nearFieldValid ? tofPollAgeMs : tofValidAgeMs;
    }
    const uint32_t flowPollAgeMs = (flowDiag.lastPollTick != 0U) ? T2M(nowTick - flowDiag.lastPollTick) : 9999U;
    const uint32_t flowMotionAgeMs = (flowDiag.lastMotionTick != 0U) ? T2M(nowTick - flowDiag.lastMotionTick) : 9999U;
    const uint32_t linkAgeMs = T2M(commanderGetInactivityTime());
    const float tofHeightM = rangeGet(rangeDown) * 0.001f;

    poshold_input_t in = {0};
    poshold_cmd_t cmd = POSHOLD_CMD_NONE;
    bool carefreeAltHold = false;
    portENTER_CRITICAL(&posholdMux);
    in.climbNorm = posholdStickClimbNorm;
    in.bodyVxNorm = posholdStickBodyVxNorm;
    in.bodyVyNorm = posholdStickBodyVyNorm;
    in.yawRateDegS = posholdStickYawRateDegS;
    in.rollDegCmd = altholdStickRollDeg;
    in.pitchDegCmd = altholdStickPitchDeg;
    carefreeAltHold = altholdStickCarefree;
    cmd = posholdPendingCmd;
    posholdPendingCmd = POSHOLD_CMD_NONE;
    portEXIT_CRITICAL(&posholdMux);

    if (cmd == POSHOLD_CMD_NONE && crtpCommanderHighLevelIsLanding()) {
      cmd = POSHOLD_CMD_LAND;
    }

    in.inPosHoldMode = isPosHoldNow;
    in.inAltHoldMode = !isPosHoldNow;
    if (!isPosHoldNow) {
      in.altSensorCfg = (uint8_t)positionEstimatorAltitudeGetSensorConfig();
      in.altEstReady = positionEstimatorAltitudeIsReady();
      in.altTofActive = positionEstimatorAltitudeIsTofActive();
      in.altTofRangeExceeded = positionEstimatorAltitudeIsTofRangeExceeded();
      float snapThrust = 0.0f;
      Axis3f snapGyro = {0};
      const bool snapOk = stabilizerGetFlightStatusSnapshot(&snapThrust, &snapGyro);
      const bool gyroQuiet = !snapOk ||
          (fabsf(snapGyro.x) <= 22.0f && fabsf(snapGyro.y) <= 22.0f);
      const bool accQuiet = !isfinite(state->acc.z) || (fabsf(state->acc.z) <= 0.11f);
      in.attitudeStationary = gyroQuiet && accQuiet;
    }
    in.motorsLocked = motorsIsActivationLocked();
#ifdef SITAW_TU_ENABLED
    in.tumbled = sitAwTuDetected();
#else
    in.tumbled = false;
#endif
#if ENABLE_LOW_BATTERY_FLIGHT_PROTECTION
    in.batteryCritical = pmIsBatteryCriticalForFlight();
#else
    in.batteryCritical = false;
#endif
    in.tofAlive = (tofDiag.measurementOk && tofPollAgeMs <= POSHOLD_TOF_FRESH_TIMEOUT_MS);
    in.tofValidFresh = (tofValidAgeMs <= POSHOLD_TOF_FRESH_TIMEOUT_MS);
    in.tofEkfFresh = (tofEkfAgeMs <= POSHOLD_TOF_FRESH_TIMEOUT_MS);
    in.tofHeightM = tofHeightM;
    in.tofRawMm = tofDiag.rawRangeMm;
    in.tofRawStatus = tofDiag.rawStatus;
    in.flowAlive = (flowPollAgeMs <= POSHOLD_FLOW_ALIVE_TIMEOUT_MS);
    in.flowMotionFresh = (flowMotionAgeMs <= POSHOLD_FLOW_MOTION_TIMEOUT_MS);
    in.flowSqual = flowDiag.squal;
    {
      const float hoverThrEst = posholdControllerGetHoverThrustEstimate();
      float lastCmdThr = 0.0f;
      controllerPidGetLastCommand(&lastCmdThr, NULL, NULL, NULL);
      const float deficitRatio = (!isPosHoldNow && !in.altTofActive) ? 0.79f : 0.80f;
      const float deepDeficitRatio = (!isPosHoldNow && !in.altTofActive) ? 0.68f : 0.64f;
      in.thrustDeficitTouchdown =
          (posholdCtx.phase == POSHOLD_PHASE_LANDING) &&
          (hoverThrEst > 20000.0f) &&
          (lastCmdThr > 0.0f) &&
          (lastCmdThr <= deficitRatio * hoverThrEst);
      in.deepThrustDeficit =
          (posholdCtx.phase == POSHOLD_PHASE_LANDING) &&
          (hoverThrEst > 20000.0f) &&
          (lastCmdThr > 0.0f) &&
          (lastCmdThr <= deepDeficitRatio * hoverThrEst);
      in.highThrustNoLift =
          (posholdCtx.phase == POSHOLD_PHASE_TAKEOFF) &&
          (hoverThrEst > 20000.0f) &&
          (lastCmdThr >= 1.18f * hoverThrEst);
    }
    in.linkAgeMs = linkAgeMs;

    const poshold_phase_t prevPhase = posholdCtx.phase;
    posholdStateStep(&posholdCtx, setpoint, state, &in, cmd, nowMs);

    if (!isPosHoldNow) {
      const bool onGroundMotorsOff =
          (posholdCtx.phase == POSHOLD_PHASE_GROUND) &&
          !posholdCtx.armedIdleActive &&
          !posholdCtx.spinupActive;
      positionEstimatorAltitudeNotifyGroundState(onGroundMotorsOff);
    }

#if ENABLE_LOW_BATTERY_FLIGHT_PROTECTION
    if (in.batteryCritical && posholdCtx.reason == POSHOLD_REASON_LOW_BATTERY &&
        prevPhase != posholdCtx.phase) {
      lowBatteryAlarmRequested = true;
    }
#endif
    if (in.tumbled && prevPhase != POSHOLD_PHASE_ESTOP &&
        posholdCtx.phase == POSHOLD_PHASE_ESTOP) {
      tumbleAlarmRequested = true;
    }

    if (prevPhase == POSHOLD_PHASE_GROUND &&
        (posholdCtx.phase == POSHOLD_PHASE_SPINUP ||
         posholdCtx.phase == POSHOLD_PHASE_TAKEOFF)) {
      /* Load verified baseline / structural hover trim cleanly before every takeoff. */
      if (isPosHoldNow) {
        posholdPdcaPlanBeforeTakeoff();
      } else {
        altholdPlanBeforeTakeoff();
      }
    } else if (posholdCtx.phase == POSHOLD_PHASE_ESTOP) {
      if (isPosHoldNow) {
        posholdPdcaResetCandidate();
        posholdLiveSessionTrimValid = false;
        posholdLiveHoverTicks = 0U;
        posholdCalibSavePending = false;
      } else {
        altholdSessionTrimSeeded = false;
      }
    } else if (prevPhase == POSHOLD_PHASE_ESTOP && posholdCtx.phase == POSHOLD_PHASE_GROUND) {
      if (isPosHoldNow) {
        posholdPdcaPlanBeforeTakeoff();
      } else {
        altholdPlanBeforeTakeoff();
      }
    } else if (prevPhase == POSHOLD_PHASE_LANDING &&
               posholdCtx.phase == POSHOLD_PHASE_GROUND) {
      if (isPosHoldNow) {
        if (posholdCtx.reason == POSHOLD_REASON_LANDED) {
          posholdPdcaCheckAndActOnLanded();
        } else {
          posholdPdcaPlanBeforeTakeoff();
        }
      } else if (posholdCtx.reason == POSHOLD_REASON_LANDED) {
        crtpCommanderHighLevelStop();
      }
    }
    if (isPosHoldNow &&
        ((prevPhase == POSHOLD_PHASE_GROUND &&
          (posholdCtx.phase == POSHOLD_PHASE_SPINUP || posholdCtx.armedIdleActive)) ||
         (posholdCtx.phase == POSHOLD_PHASE_GROUND && posholdCtx.armedIdleActive) ||
         (prevPhase == POSHOLD_PHASE_SPINUP && posholdCtx.phase == POSHOLD_PHASE_TAKEOFF) ||
         (posholdCtx.phase == POSHOLD_PHASE_TAKEOFF && !posholdCtx.xyLocked))) {
      estimatorKalmanRequestXYReset();
      posholdCtx.holdX = 0.0f;
      posholdCtx.holdY = 0.0f;
    }
    positionControllerSetVerticalLandingProtection(false);
    positionControllerSetVerticalDescentThrustLimit(false);
    positionControllerSetPosHoldLanding(posholdCtx.landingProtection,
                                        posholdCtx.touchdownSpoolActive);
    altHoldHoverActive = (posholdCtx.phase == POSHOLD_PHASE_HOVER);

    /* Preserve original ALTHOLD_MODE Carefree heading transform whenever airborne. */
    if (!isPosHoldNow && setpoint->mode.z != modeDisable && carefreeAltHold) {
      if (!carefreeFrontValid || previousYawMode != CAREFREE || carefreeResetFront) {
        carefreeFrontYaw = state->attitude.yaw;
        carefreeFrontValid = true;
        carefreeResetFront = false;
      }
      previousYawMode = CAREFREE;
      float yawDelta = state->attitude.yaw - carefreeFrontYaw;
      while (yawDelta > 180.0f) yawDelta -= 360.0f;
      while (yawDelta < -180.0f) yawDelta += 360.0f;
      rotateYaw(setpoint, yawDelta * (float)M_PI / 180.0f);
    } else {
      carefreeFrontValid = false;
      previousYawMode = XMODE;
    }

    poshold_log_sample_t sample = {0};
    sample.uptimeMs = nowMs;
    sample.flightMode = (uint8_t)flight_mode;
    sample.phase = (uint8_t)posholdCtx.phase;
    sample.reason = (uint8_t)posholdCtx.reason;
    sample.targetX = posholdCtx.holdX;
    sample.targetY = posholdCtx.holdY;
    sample.targetZ = posholdCtx.targetZ;
    sample.estX = state->position.x;
    sample.estY = state->position.y;
    sample.estZ = state->position.z;
    sample.estVx = state->velocity.x;
    sample.estVy = state->velocity.y;
    sample.estVz = state->velocity.z;
    sample.roll = state->attitude.roll;
    sample.pitch = state->attitude.pitch;
    sample.yaw = state->attitude.yaw;
    controllerPidGetLastCommand(&sample.cmdThrust, &sample.cmdRoll,
                                &sample.cmdPitch, &sample.cmdYaw);
    sample.m1 = (uint16_t)motor_ratios[0];
    sample.m2 = (uint16_t)motor_ratios[1];
    sample.m3 = (uint16_t)motor_ratios[2];
    sample.m4 = (uint16_t)motor_ratios[3];
    sample.tofMm = (uint16_t)rangeGet(rangeDown);
    sample.tofRawMm = tofDiag.rawRangeMm;
    sample.tofRawStatus = tofDiag.rawStatus;
    sample.tofOk = tofDiag.measurementOk ? 1U : 0U;
    sample.tofPollAgeMs = clampAgeMs(tofPollAgeMs);
    sample.tofValidAgeMs = clampAgeMs(tofValidAgeMs);
    sample.tofEkfAgeMs = clampAgeMs(tofEkfAgeMs);
    sample.flowMotion = isPosHoldNow ? flowDiag.motion : in.altSensorCfg;
    sample.flowSqual = flowDiag.squal;
    sample.flowShutter = flowDiag.shutter;
    sample.flowDx = flowDiag.deltaX;
    sample.flowDy = flowDiag.deltaY;
    sample.flowPollAgeMs = clampAgeMs(flowPollAgeMs);
    sample.flowMotionAgeMs = clampAgeMs(flowMotionAgeMs);
    sample.batteryV = pmGetBatteryVoltage();
    sample.linkAgeMs = clampAgeMs(linkAgeMs);

    const bool eventChanged = (cmd != POSHOLD_CMD_NONE) ||
                              (sample.phase != posholdLastLoggedPhase) ||
                              (sample.reason != posholdLastLoggedReason);
    const bool intervalDue = (nowMs - posholdLastLogMs) >= POSHOLD_LOG_INTERVAL_MS;

    portENTER_CRITICAL(&posholdMux);
    posholdLatestSample = sample;
    if (eventChanged || intervalDue) {
      posholdLogRing[posholdLogHead] = sample;
      posholdLogHead = (posholdLogHead + 1U) % POSHOLD_LOG_CAPACITY;
      if (posholdLogCount < POSHOLD_LOG_CAPACITY) {
        posholdLogCount++;
      }
      posholdLastLogMs = nowMs;
      posholdLastLoggedPhase = sample.phase;
      posholdLastLoggedReason = sample.reason;
    }
    portEXIT_CRITICAL(&posholdMux);
    return;
  }

  // Preserve the legacy RPYT behavior: yaw-mode transforms were only applied
  // outside position-set mode while yaw was controlled as a rate.
  if (flight_mode == STABILIZE_MODE) {
    const TickType_t nowTick = xTaskGetTickCount();
    const uint32_t nowMs = T2M(nowTick);
    const uint32_t linkAgeMs = T2M(commanderGetInactivityTime());
    poshold_cmd_t cmd = POSHOLD_CMD_NONE;
    bool needStep = false;
    portENTER_CRITICAL(&posholdMux);
    cmd = posholdPendingCmd;
    posholdPendingCmd = POSHOLD_CMD_NONE;
    needStep = (cmd != POSHOLD_CMD_NONE) ||
               posholdCtx.armedIdleActive ||
               (posholdCtx.pendingArmIdleUntilMs != 0U) ||
               (posholdCtx.phase == POSHOLD_PHASE_ESTOP);
    portEXIT_CRITICAL(&posholdMux);

    if (needStep) {
      poshold_input_t in = {0};
      in.inStabilizeMode = true;
      in.motorsLocked = motorsIsActivationLocked();
#ifdef SITAW_TU_ENABLED
      in.tumbled = sitAwTuDetected();
#endif
#if ENABLE_LOW_BATTERY_FLIGHT_PROTECTION
      in.batteryCritical = pmIsBatteryCriticalForFlight();
#endif
      in.linkAgeMs = linkAgeMs;
      setpoint_t checkSp = {0};
      posholdStateStep(&posholdCtx, &checkSp, state, &in, cmd, nowMs);
      if (posholdCtx.phase == POSHOLD_PHASE_ESTOP) {
        memset(setpoint, 0, sizeof(*setpoint));
        setpoint->mode.z = modeDisable;
        setpoint->thrust = 0.0f;
      } else if (posholdCtx.phase == POSHOLD_PHASE_GROUND && posholdCtx.armedIdleActive) {
        *setpoint = checkSp;
      }
    }

    poshold_log_sample_t sample = {0};
    sample.uptimeMs = nowMs;
    sample.flightMode = (uint8_t)flight_mode;
    sample.phase = (uint8_t)posholdCtx.phase;
    sample.reason = (uint8_t)posholdCtx.reason;
    sample.roll = state->attitude.roll;
    sample.pitch = state->attitude.pitch;
    sample.yaw = state->attitude.yaw;
    controllerPidGetLastCommand(&sample.cmdThrust, &sample.cmdRoll,
                                &sample.cmdPitch, &sample.cmdYaw);
    sample.m1 = (uint16_t)motor_ratios[0];
    sample.m2 = (uint16_t)motor_ratios[1];
    sample.m3 = (uint16_t)motor_ratios[2];
    sample.m4 = (uint16_t)motor_ratios[3];
    sample.batteryV = pmGetBatteryVoltage();
    sample.linkAgeMs = clampAgeMs(linkAgeMs);
    portENTER_CRITICAL(&posholdMux);
    posholdLatestSample = sample;
    portEXIT_CRITICAL(&posholdMux);
  }

  if (posSetMode || stabilizationModeYaw != RATE)
  {
    return;
  }

  if (yawMode != CAREFREE)
  {
    if (yawMode == PLUSMODE)
    {
      rotateYaw(setpoint, 45 * M_PI / 180);
    }

    carefreeFrontValid = false;
    previousYawMode = yawMode;
    return;
  }

  if (!carefreeFrontValid || previousYawMode != CAREFREE || carefreeResetFront)
  {
    carefreeFrontYaw = state->attitude.yaw;
    carefreeFrontValid = true;
    carefreeResetFront = false;
  }
  previousYawMode = yawMode;

  float yawDelta = state->attitude.yaw - carefreeFrontYaw;
  while (yawDelta > 180.0f)
  {
    yawDelta -= 360.0f;
  }
  while (yawDelta < -180.0f)
  {
    yawDelta += 360.0f;
  }

  switch (yawMode)
  {
    case CAREFREE:
      if (setpoint->mode.x == modeDisable && setpoint->mode.y == modeDisable)
      {
        // Convert world-referenced stick input to the current body frame.
        rotateYaw(setpoint, yawDelta * M_PI / 180.0f);
      }
      else if (setpoint->mode.x == modeVelocity && setpoint->mode.y == modeVelocity)
      {
        // Express stick velocity in the world frame fixed when carefree was enabled.
        float frontRad = carefreeFrontYaw * M_PI / 180.0f;
        float cosFront = cosf(frontRad);
        float sinFront = sinf(frontRad);
        float bodyVx = setpoint->velocity.x;
        float bodyVy = setpoint->velocity.y;

        setpoint->velocity.x = bodyVx * cosFront - bodyVy * sinFront;
        setpoint->velocity.y = bodyVy * cosFront + bodyVx * sinFront;
        setpoint->velocity_body = false;
      }
      break;
    case PLUSMODE:
      rotateYaw(setpoint, 45 * M_PI / 180);
      break;
    case XMODE: // Fall through
    default:
      // Default in x-mode. Do nothing
      break;
  }
}

extern bool crtpCommanderHighLevelIsLanding(void);  

void crtpCommanderRpytDecodeSetpoint(setpoint_t *setpoint, CRTPPacket *pk)
{
  struct CommanderCrtpLegacyValues *values = (struct CommanderCrtpLegacyValues*)pk->data;

  /*
   * Keep the legacy RPYT payload and port unchanged. New controllers carry
   * the carefree switch in the CRTP header's reserved field, while legacy
   * apps naturally send zero and therefore retain X-mode behavior.
   */
  yawMode = (!posHoldMode && pk->reserved == 1U) ? CAREFREE : XMODE;
  // if (CAREFREE==yawMode)
  // {
  //   DEBUG_PRINTW("CAREFREE\n");
  // }

  if (commanderGetActivePriority() == COMMANDER_PRIORITY_DISABLE) {
    if (!thrustLocked) {
      DEBUG_PRINTW("thrust locked: control resumed after shutdown\n");
    }
    thrustLocked = true;
  }
  if (values->thrust == 0) {
    thrustLocked = false;
  }

  // Thrust
  uint16_t rawThrust = values->thrust;
  updateActivationThrottle(rawThrust);

  if (posHoldMode || flight_mode == ALTHOLD_MODE) {
    float climbNorm = ((float)rawThrust - (float)ALT_HOLD_THRUST_CENTER) /
                      (float)ALT_HOLD_THRUST_CENTER;
    climbNorm = constrain(climbNorm, -1.0f, 1.0f);
    if (fabsf(climbNorm) < 0.04f) {
      climbNorm = 0.0f;
    }

    const float cleanRoll =
        (isfinite(values->roll) && fabsf(values->roll) >= 0.15f) ? values->roll : 0.0f;
    const float cleanPitch =
        (isfinite(values->pitch) && fabsf(values->pitch) >= 0.15f) ? values->pitch : 0.0f;
    const float cleanYaw =
        (isfinite(values->yaw) && fabsf(values->yaw) >= 0.50f) ? values->yaw : 0.0f;

    float bodyVxNorm = constrain(-cleanPitch / 15.0f, -1.0f, 1.0f);
    float bodyVyNorm = constrain(-cleanRoll / 15.0f, -1.0f, 1.0f);
    const float rollCmd = constrain(cleanRoll, -15.0f, 15.0f);
    const float pitchCmd = constrain(cleanPitch, -15.0f, 15.0f);

    portENTER_CRITICAL(&posholdMux);
    posholdStickClimbNorm = climbNorm;
    posholdStickBodyVxNorm = bodyVxNorm;
    posholdStickBodyVyNorm = bodyVyNorm;
    posholdStickYawRateDegS = cleanYaw;
    altholdStickRollDeg = rollCmd;
    altholdStickPitchDeg = pitchCmd;
    altholdStickCarefree = (!posHoldMode && pk->reserved == 1U);
    portEXIT_CRITICAL(&posholdMux);

    memset(setpoint, 0, sizeof(*setpoint));
    setpoint->mode.z = modeDisable;
    setpoint->mode.x = modeDisable;
    setpoint->mode.y = modeDisable;
    return;
  }

#ifdef SITAW_TU_ENABLED
  /* A tumbled emergency stop is intentionally latched. Report the reason
   * once for each new zero-to-nonzero throttle attempt without continuously
   * replaying the melody while the stick remains raised. */
  if (sitAwTuDetected()) {
    if (rawThrust == 0U) {
      tumbleAlarmIssuedForStick = false;
    } else if (!tumbleAlarmIssuedForStick) {
      tumbleAlarmRequested = true;
      tumbleAlarmIssuedForStick = true;
    }
  } else {
    tumbleAlarmIssuedForStick = false;
  }
#endif

#if ENABLE_LOW_BATTERY_FLIGHT_PROTECTION
  const bool batteryCritical = pmIsBatteryCriticalForFlight();

  if (batteryCritical && altHoldMode) {
    if (altHoldTakeoffActive) {
      /* Only Z is captured below. The normal roll/pitch/yaw and POS_HOLD XY
       * processing later in this function remains available for avoidance. */
      landing = true;
      lowBatteryAlarmRequested = true;
    } else {
      /* Critical voltage on the ground is a hard takeoff lock. */
      thrustLocked = true;
      if (rawThrust == 0U) {
        lowBatteryAlarmIssuedForStick = false;
      } else if (!lowBatteryAlarmIssuedForStick) {
        lowBatteryAlarmRequested = true;
        lowBatteryAlarmIssuedForStick = true;
      }
    }
  }
#endif

  if (flight_mode == STABILIZE_MODE) {
    bool estopLocked = false;
    portENTER_CRITICAL(&posholdMux);
    if (posholdCtx.phase == POSHOLD_PHASE_ESTOP) {
      estopLocked = true;
    } else if (rawThrust >= MIN_THRUST &&
               (posholdCtx.armedIdleActive || posholdCtx.pendingArmIdleUntilMs != 0U)) {
      /* Instant manual throttle takeover cancels ground check / idle cleanly. */
      posholdCtx.pendingArmIdleUntilMs = 0U;
      posholdCtx.armedIdleStartMs = 0U;
      posholdCtx.armedIdleRemainMs = 0U;
      posholdCtx.propTestSpinMs = 0U;
      posholdCtx.armedIdleActive = false;
      posholdCtx.propTestActive = false;
      motorCheckAbortRunningLocked();
    }
    portEXIT_CRITICAL(&posholdMux);
    if (estopLocked) {
      rawThrust = 0U;
      thrustLocked = true;
    }
  }

  if (thrustLocked || (rawThrust < MIN_THRUST)) {
    setpoint->thrust = 0;
  } else {
    setpoint->thrust = fminf(rawThrust, MAX_THRUST);
#if ENABLE_LOW_BATTERY_FLIGHT_PROTECTION
    if (batteryCritical && flight_mode == STABILIZE_MODE &&
        setpoint->thrust > MANUAL_LOW_BATTERY_MAX_THRUST) {
      setpoint->thrust = MANUAL_LOW_BATTERY_MAX_THRUST;
    }
#endif
  }

  if (altHoldMode) {
    altHoldHoverActive = false;

    setpoint->thrust = 0;
    setpoint->mode.z = modeVelocity;

    const uint16_t thrustLow = ALT_HOLD_THRUST_CENTER - ALT_HOLD_THRUST_DEADZONE;
    const uint16_t thrustHigh = ALT_HOLD_THRUST_CENTER + ALT_HOLD_THRUST_DEADZONE;
    const bool barometerPrimary = positionEstimatorAltitudeBarometerIsPrimary();
    const float maxRiseSpeed = barometerPrimary ?
        BAROMETER_MAX_RISE_SPEED : ALT_HOLD_MAX_RISE_SPEED;
    const float maxFallSpeed = barometerPrimary ?
        BAROMETER_MAX_FALL_SPEED : ALT_HOLD_MAX_FALL_SPEED;

    if (rawThrust > thrustHigh) {
      setpoint->velocity.z = maxRiseSpeed *
                             (float)(rawThrust - thrustHigh) /
                             (float)(UINT16_MAX - thrustHigh);
    } else if (rawThrust < thrustLow) {
      setpoint->velocity.z = -maxFallSpeed *
                              (float)(thrustLow - rawThrust) /
                              (float)thrustLow;
    } else {
      setpoint->velocity.z = 0.0f;
    }

    // Do not let the position controller apply hover thrust merely because an
    // altitude-controlled mode was detected. First observe a non-rising stick,
    // then require a later, explicit upward command to activate takeoff.
    if (thrustLocked) {
      altHoldTakeoffReady = false;
      altHoldTakeoffActive = false;
      landing = false;
      altHoldLandingConditionStartTick = 0;
      altHoldLandingCountdownStartTick = 0;
    }

    if (!altHoldTakeoffActive) {
      if (!thrustLocked && rawThrust <= thrustHigh) {
        altHoldTakeoffReady = true;
      } else if (!thrustLocked && altHoldTakeoffReady) {
        altHoldTakeoffActive = true;
        altHoldTakeoffStartTick = xTaskGetTickCount();
      }

      if (!altHoldTakeoffActive) {
        setpoint->mode.z = modeDisable;
        setpoint->thrust = 0;
        setpoint->velocity.z = 0.0f;
      }
    }

    const TickType_t now = xTaskGetTickCount();
    float heightMm = rangeGet(rangeDown);
    bool landingHeightValid = !barometerPrimary &&
        isfinite(heightMm) && heightMm > 0.0f;
    bool negativeBaroStopHeight = false;
    bool baroRelativeValid = false;
    float baroRelativeHeight = 0.0f;
    if (barometerPrimary) {
      if (positionEstimatorAltitudeGetFilteredBaroRelative(&baroRelativeHeight)) {
        baroRelativeValid = isfinite(baroRelativeHeight);
        heightMm = baroRelativeHeight * 1000.0f;
        if (isfinite(heightMm)) {
          landingHeightValid = heightMm > -500.0f;
          negativeBaroStopHeight =
              heightMm <= ALT_HOLD_NEGATIVE_STOP_HEIGHT_MM;
        }
      }
    }

    /* Reset the barometer ground reference only after landing has stopped the
     * motors and the pressure has had time to settle. This state machine is
     * non-blocking: an explicit new ascent command cancels it immediately, so
     * the pilot never has to wait for the reset before taking off again. */
    if (altHoldRelativeResetPending) {
      const bool newTakeoffIntent = altHoldTakeoffActive || rawThrust > thrustHigh;
      if (!barometerPrimary || newTakeoffIntent) {
        altHoldRelativeResetPending = false;
        altHoldRelativeResetStartTick = 0;
        altHoldRelativeStableStartTick = 0;
      } else if (baroRelativeValid) {
        const uint32_t resetElapsedMs =
            T2M(now - altHoldRelativeResetStartTick);

        if (resetElapsedMs >= ALT_HOLD_RESET_MIN_WAIT_MS) {
          if (altHoldRelativeStableStartTick == 0) {
            altHoldRelativeStableStartTick = now;
            altHoldRelativeStableMin = baroRelativeHeight;
            altHoldRelativeStableMax = baroRelativeHeight;
          } else {
            altHoldRelativeStableMin =
                fminf(altHoldRelativeStableMin, baroRelativeHeight);
            altHoldRelativeStableMax =
                fmaxf(altHoldRelativeStableMax, baroRelativeHeight);

            if (altHoldRelativeStableMax - altHoldRelativeStableMin >
                ALT_HOLD_RESET_STABLE_RANGE_M) {
              altHoldRelativeStableStartTick = now;
              altHoldRelativeStableMin = baroRelativeHeight;
              altHoldRelativeStableMax = baroRelativeHeight;
            }
          }

          const bool pressureStable = altHoldRelativeStableStartTick != 0 &&
              T2M(now - altHoldRelativeStableStartTick) >=
                  ALT_HOLD_RESET_STABLE_MS;
          const bool maximumWaitExpired =
              resetElapsedMs >= ALT_HOLD_RESET_MAX_WAIT_MS;
          if (pressureStable || maximumWaitExpired) {
            positionEstimatorAltitudeRequestRelativeReset();
            altHoldRelativeResetPending = false;
            altHoldRelativeResetStartTick = 0;
            altHoldRelativeStableStartTick = 0;
            DEBUG_PRINTI("Ground height reference reset after landing\n");
          }
        }
      }
    }

    const bool belowLandingTriggerHeight = landingHeightValid &&
        heightMm <= ALT_HOLD_LANDING_HEIGHT_MM;
    bool stopImmediatelyAfterLandingConfirm = false;
    /* Manual landing requires explicit low throttle for 600 ms. A plausible
     * sub-0.6 m height starts the normal settling descent. A debounced barometer
     * reading below -0.15 m is treated as near-ground downwash/reference error
     * and stops immediately instead of allowing a return to height hold. */
    const bool manualLandingCondition = altHoldTakeoffActive && !landing &&
        rawThrust <= ALT_HOLD_LANDING_THRUST_MAX &&
        (belowLandingTriggerHeight || negativeBaroStopHeight);
    if (manualLandingCondition) {
      if (altHoldLandingConditionStartTick == 0) {
        altHoldLandingConditionStartTick = now;
      } else if (T2M(now - altHoldLandingConditionStartTick) >=
                 ALT_HOLD_LANDING_CONFIRM_MS) {
        landing = true;
        altHoldLandingCountdownStartTick = now;
        altHoldLandingConditionStartTick = 0;
        stopImmediatelyAfterLandingConfirm = negativeBaroStopHeight;
        DEBUG_PRINTI("Manual landing latched at %ld mm\n", (long)heightMm);
      }
    } else if (!landing) {
      altHoldLandingConditionStartTick = 0;
    }

    // Only latch an automatic landing while the altitude controller is
    // already flying. A landing command received on the ground must not arm
    // the motors.
    if (altHoldTakeoffActive && crtpCommanderHighLevelIsLanding()) {
      landing = true;
      altHoldLandingConditionStartTick = 0;
    }

    /* A high-level landing may start far above the reliable near-ground
     * barometer region. Start its stop countdown only after reaching 0.6 m. */
    if (landing && altHoldLandingCountdownStartTick == 0 &&
        belowLandingTriggerHeight) {
      altHoldLandingCountdownStartTick = now;
    }

    /* Once landing is latched, reset accumulated vertical corrections and
     * prevent the controller from commanding above nominal hover thrust.
     * This removes the near-ground upward kick while retaining controlled
     * braking and manual roll/pitch/yaw authority. */
    /* Full-low throttle in barometer-only ALTHOLD is an explicit descent
     * request. Preserve PID state, but allow only a small positive braking
     * correction while the pilot is trying to land. Keep this strictly out of
     * manual and POS_HOLD modes. */
    const bool lowThrottleDescentProtection =
        flight_mode == ALTHOLD_MODE && altHoldTakeoffActive &&
        rawThrust <= ALT_HOLD_LANDING_THRUST_MAX;
    positionControllerSetVerticalDescentThrustLimit(
        lowThrottleDescentProtection && !landing);
    positionControllerSetVerticalLandingProtection(landing);

    // Automatic landing owns only the vertical axis. Manual attitude control
    // remains available, while an upward throttle command cannot cancel the
    // descent accidentally.
    if (landing) {
      setpoint->mode.z = modeVelocity;
      setpoint->velocity.z = -ALT_HOLD_LANDING_SPEED;
    }

    altHoldHoverActive = altHoldTakeoffActive && !landing &&
        rawThrust >= thrustLow && rawThrust <= thrustHigh;

    const bool landingCountdownExpired =
        altHoldLandingCountdownStartTick != 0 &&
        T2M(now - altHoldLandingCountdownStartTick) >=
            ALT_HOLD_LANDING_SETTLE_MS;
    /* Height is deliberately not consulted after the 0.6 m entry has
     * started the countdown. Barometer noise near the ground must not stop
     * the motors early; the latched landing always gets its full settle time. */
    const bool landingComplete = altHoldTakeoffActive && landing &&
        (landingCountdownExpired || stopImmediatelyAfterLandingConfirm);

    // Automatic and manual landing share the same motor-stop cleanup.
    if (landingComplete) {
      altitudeCeilingActive = false;
      altHoldTakeoffReady = false;
      altHoldTakeoffActive = false;
      altHoldTakeoffStartTick = 0;
      altHoldLandingConditionStartTick = 0;
      altHoldLandingCountdownStartTick = 0;
      altHoldHoverActive = false;
      landing = false;
      thrustLocked = true;
      positionControllerSetVerticalLandingProtection(false);
      positionControllerSetVerticalDescentThrustLimit(false);

      crtpCommanderHighLevelStop();
      if (barometerPrimary) {
        altHoldRelativeResetPending = true;
        altHoldRelativeResetStartTick = now;
        altHoldRelativeStableStartTick = 0;
      }
      memcpy(setpoint, &nullSetpoint, sizeof(*setpoint));
      return;
    }

    #if 0

    if (heightMm >= ALT_HOLD_MAX_HEIGHT_MM) {
      altitudeCeilingActive = true;
    }

    // Re-arm ascent only after the pilot explicitly commands descent and the
    // craft is safely below the ceiling. This prevents range noise from
    // repeatedly switching ascent on and off near the height limit.
    if (altitudeCeilingActive &&
        setpoint->velocity.z < 0.0f &&
        heightMm > 0.0f &&
        heightMm <= ALT_HOLD_RELEASE_MM) {
      altitudeCeilingActive = false;
    }

    if (setpoint->velocity.z > 0.0f) {
      if (heightMm <= 0.0f || altitudeCeilingActive) {
        setpoint->velocity.z = 0.0f;
      } else if (heightMm > ALT_HOLD_SLOWDOWN_MM) {
        const float ceilingScale =
            (ALT_HOLD_MAX_HEIGHT_MM - heightMm) /
            (ALT_HOLD_MAX_HEIGHT_MM - ALT_HOLD_SLOWDOWN_MM);

        setpoint->velocity.z *= fmaxf(0.0f, fminf(1.0f, ceilingScale));
      }

      if (altHoldTakeoffActive) {
        const uint32_t elapsedMs = T2M(xTaskGetTickCount() - altHoldTakeoffStartTick);
        const float ramp = fminf(1.0f,
                                 (float)elapsedMs / (float)ALT_HOLD_TAKEOFF_RAMP_MS);
        float takeoffSpeedLimit = ALT_HOLD_TAKEOFF_SPEED +
            (ALT_HOLD_MAX_RISE_SPEED - ALT_HOLD_TAKEOFF_SPEED) * ramp;

        // Keep the first 25 cm especially gentle. Once clear of the ground,
        // the time ramp above still prevents a sudden jump to full climb rate.
        if (heightMm < ALT_HOLD_LOW_HEIGHT_MM) {
          const float heightScale = fmaxf(0.0f,
              fminf(1.0f, heightMm / ALT_HOLD_LOW_HEIGHT_MM));
          const float lowHeightLimit = ALT_HOLD_TAKEOFF_SPEED +
              (ALT_HOLD_LOW_SPEED - ALT_HOLD_TAKEOFF_SPEED) * heightScale;
          takeoffSpeedLimit = fminf(takeoffSpeedLimit, lowHeightLimit);
        }

        setpoint->velocity.z = fminf(setpoint->velocity.z, takeoffSpeedLimit);
      }
    }

    #endif 
  } else {
    altitudeCeilingActive = false;
    altHoldTakeoffReady = false;
    altHoldTakeoffActive = false;
    landing = false;
    altHoldTakeoffStartTick = 0;
    altHoldLandingConditionStartTick = 0;
    altHoldLandingCountdownStartTick = 0;
    altHoldHoverActive = false;
    positionControllerSetVerticalLandingProtection(false);
    positionControllerSetVerticalDescentThrustLimit(false);
    setpoint->mode.z = modeDisable;
  }

#if ENABLE_LOW_BATTERY_FLIGHT_PROTECTION
  /* In manual stabilize mode the pilot retains full throttle authority.
   * Open-loop thrust reduction cannot guarantee a controlled descent. */
  if (!batteryCritical) {
    posSetLowBatteryLanding = false;
    posSetLowBatteryLandingStartTick = 0;
  }
#endif

  // roll/pitch
  if (posHoldMode && altHoldTakeoffActive) {
    setpoint->mode.x = modeVelocity;
    setpoint->mode.y = modeVelocity;
    setpoint->mode.roll = modeDisable;
    setpoint->mode.pitch = modeDisable;
    setpoint->velocity_body = true;

    setpoint->velocity.x = -values->pitch/30.0f;
    setpoint->velocity.y = -values->roll/30.0f;
    setpoint->attitude.roll  = 0;
    setpoint->attitude.pitch = 0;
  } else if (posSetMode && values->thrust != 0) {
    setpoint->mode.x = modeAbs;
    setpoint->mode.y = modeAbs;
    setpoint->mode.z = modeAbs;
    setpoint->mode.roll = modeDisable;
    setpoint->mode.pitch = modeDisable;
    setpoint->mode.yaw = modeAbs;

    setpoint->position.x = -values->pitch;
    setpoint->position.y = values->roll;
    setpoint->position.z = values->thrust/1000.0f;

    setpoint->attitude.roll  = 0;
    setpoint->attitude.pitch = 0;
    setpoint->attitude.yaw = values->yaw;
    setpoint->thrust = 0;
  } else {
    setpoint->mode.x = modeDisable;
    setpoint->mode.y = modeDisable;

    if (stabilizationModeRoll == RATE) {
      setpoint->mode.roll = modeVelocity;
      setpoint->attitudeRate.roll = values->roll;
      setpoint->attitude.roll = 0;
    } else {
      setpoint->mode.roll = modeAbs;
      setpoint->attitudeRate.roll = 0;
      setpoint->attitude.roll = shapeStabilizeTiltDeg(values->roll);
    }

    if (stabilizationModePitch == RATE) {
      setpoint->mode.pitch = modeVelocity;
      setpoint->attitudeRate.pitch = values->pitch;
      setpoint->attitude.pitch = 0;
    } else {
      setpoint->mode.pitch = modeAbs;
      setpoint->attitudeRate.pitch = 0;
      setpoint->attitude.pitch = shapeStabilizeTiltDeg(values->pitch);
    }

    setpoint->velocity.x = 0;
    setpoint->velocity.y = 0;
  }

#if ENABLE_LOW_BATTERY_FLIGHT_PROTECTION
  if (batteryCritical && flight_mode == POSSET_MODE) {
    const TickType_t now = xTaskGetTickCount();
    if (!posSetLowBatteryLanding && !thrustLocked &&
        rawThrust >= MIN_THRUST) {
      posSetLowBatteryLanding = true;
      posSetLowBatteryLandingStartTick = now;
      lowBatteryAlarmRequested = true;
      DEBUG_PRINTW("POSSET low-battery landing started\n");
    }

    if (posSetLowBatteryLanding) {
      /* Override only Z. The existing X/Y command remains active so the
       * pilot can still steer away from obstacles during descent. */
      setpoint->mode.z = modeVelocity;
      setpoint->velocity.z = -ALT_HOLD_LANDING_SPEED;
      setpoint->thrust = 0;
      if (T2M(now - posSetLowBatteryLandingStartTick) >=
          MANUAL_LOW_BATTERY_LANDING_MS) {
        posSetLowBatteryLanding = false;
        thrustLocked = true;
        memcpy(setpoint, &nullSetpoint, sizeof(*setpoint));
        lowBatteryAlarmRequested = true;
        DEBUG_PRINTW("POSSET low-battery landing complete\n");
      }
    } else {
      setpoint->mode.z = modeDisable;
      setpoint->thrust = 0;
      thrustLocked = true;
      if (rawThrust == 0U) {
        lowBatteryAlarmIssuedForStick = false;
      } else if (!lowBatteryAlarmIssuedForStick) {
        lowBatteryAlarmRequested = true;
        lowBatteryAlarmIssuedForStick = true;
      }
    }
  }
#endif

  // Yaw
  if (!posSetMode) {
    if (stabilizationModeYaw == RATE) {
      // legacy rate input is inverted
      setpoint->attitudeRate.yaw = -values->yaw;
      setpoint->mode.yaw = modeVelocity;
    } else {
      setpoint->mode.yaw = modeAbs;
      setpoint->attitudeRate.yaw = 0;
      setpoint->attitude.yaw = values->yaw;
    }
  }
}

// Params for flight modes
PARAM_GROUP_START(flightmode)
PARAM_ADD(PARAM_UINT8, althold, &altHoldMode)
PARAM_ADD(PARAM_UINT8, poshold, &posHoldMode)
PARAM_ADD(PARAM_UINT8, posSet, &posSetMode)
PARAM_ADD(PARAM_UINT8, yawMode, &yawMode)
PARAM_ADD(PARAM_UINT8, yawRst, &carefreeResetFront)
PARAM_ADD(PARAM_UINT8, stabModeRoll, &stabilizationModeRoll)
PARAM_ADD(PARAM_UINT8, stabModePitch, &stabilizationModePitch)
PARAM_ADD(PARAM_UINT8, stabModeYaw, &stabilizationModeYaw)
PARAM_GROUP_STOP(flightmode)
