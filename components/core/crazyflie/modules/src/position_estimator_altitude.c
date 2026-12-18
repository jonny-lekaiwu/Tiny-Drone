/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie Firmware
 *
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
 * position_estimator_altitude.c: Altitude-only position estimator
 * supporting Baro-only, ToF-only, and height-domain Baro+ToF Kalman fusion.
 */

#define DEBUG_MODULE "ALT_EST"

#include "stm32_legacy.h"
#include "FreeRTOS.h"
#include "task.h"

#include "debug_cf.h"
#include "log.h"
#include "param.h"
#include "num.h"
#include "position_estimator.h"
#include "poshold_state.h"
#include "zranger2.h"
#include <math.h>

#define G_ACCEL 9.81f
#define BARO_REFERENCE_SAMPLES         16U
#define BARO_REFERENCE_MAX_VARIANCE    0.06f
#define DEG_TO_RAD_F                   0.017453292519943295f

/* Height-domain fusion envelope for VL53L1X (MEDIUM mode) + Barometer:
 * - [0.00m .. 1.15m]: ToF dominant (mm-accurate, immune to ground-effect pressure dome)
 * - [1.15m .. 1.95m]: Smooth Hermite variance transition + online Baro-to-ToF drift alignment
 * - [>1.95m or ToF out-of-range]: Barometer + IMU primary with bumpless handoff */
#define TOF_DOMINANT_TOP_M             1.15f
#define TOF_HANDOFF_TOP_M              1.95f
#define TOF_VALID_MAX_M                3.60f
#define TOF_BARO_ALIGN_MIN_Z_M         0.25f
#define TOF_BARO_ALIGN_MAX_Z_M         1.60f
#define BARO_NEAR_GROUND_CUSHION_M     0.32f
#define GROUND_SETTLE_DELAY_MS         650U
#define TOF_FRESH_TIMEOUT_MS           100U
#define TOF_ACTIVE_TIMEOUT_MS          180U

#define TOF_CONFIDENCE_STDDEV_SCALE    0.12f
#define TOF_HIGH_CONFIDENCE_THRESHOLD  0.55f
/* Continuous-time white-noise accel PSD [(m/s^2)^2 / Hz]: keeps Kalman gains invariant
 * across actual stabilizer loop rates (235 Hz .. 500 Hz) while giving Baro-only gains
 * matching proven main (~0.21/0.39) and ToF gains matching POSHOLD EKF (~0.65/4.3). */
#define KALMAN_ACCEL_PSD               0.06f
#define KALMAN_ACCEL_BIAS_NOISE        0.04f
#define KALMAN_ACCEL_BIAS_MAX          1.20f   /* +-0.122 g max vertical acc bias */
#define KALMAN_BARO_MIN_VARIANCE       0.0225f /* (0.15 m)^2, matches proven main */
#define KALMAN_TOF_MIN_VARIANCE        0.0001f /* (0.010 m)^2, matches POSHOLD EKF */
#define KALMAN_TOF_HUBER_SIGMA         5.0f
#define KALMAN_TOF_HUBER_GATE_MIN      0.35f
#define KALMAN_TOF_HUBER_WEIGHT_MIN    0.25f
#define KALMAN_BARO_HUBER_SIGMA        3.5f
#define KALMAN_BARO_HUBER_GATE_MIN     0.45f
#define KALMAN_BARO_HUBER_WEIGHT_MIN   0.10f

enum {
  FUSION_MODE_BARO_ONLY     = 0,
  FUSION_MODE_TOF_PRIORITY  = 1,
  FUSION_MODE_BLENDED       = 2,
  FUSION_MODE_BARO_PRIORITY = 3,
  FUSION_MODE_TOF_OOR_HOLD  = 4,
};

struct selfState_s {
  float estimatedZ;
  float velocityZ;
  float estAlphaZrange;
  float estAlphaAsl;
  float velocityFactor;
  float vAccDeadband;
  float velZAlpha;
  float estimatedVZ;
};

static struct selfState_s state = {
  .estimatedZ = 0.0f,
  .velocityZ = 0.0f,
  .estAlphaZrange = 0.90f,
  .estAlphaAsl = 0.997f,
  .velocityFactor = 1.0f,
  .vAccDeadband = 0.04f,
  .velZAlpha = 0.995f,
  .estimatedVZ = 0.0f,
};

/* 3-state vertical Kalman estimator [z, vz, accBias] running IMU prediction at
 * attitude rate and asynchronous Huber-gated ToF / Barometer updates. */
typedef struct {
  bool enabled;
  bool hasBaro;
  bool hasTof;
  bool initialized;
  bool baroReferenceValid;
  bool baroRelativeValid;
  bool tofSeen;
  bool tofActiveNow;
  bool tofRangeExceeded;
  bool onGroundMotorsOff;
  float z;
  float vz;
  float accBias;
  float lastAcc;
  float baroReference;
  float lastBaroAsl;
  float baroReferenceMean;
  float baroReferenceM2;
  float baroReferenceVariance;
  float filteredBaroRelative;
  float correctedTof;
  float tofConfidence;
  float covariance[3][3];
  float baroInnovation;
  float tofInnovation;
  uint8_t fusionMode;
  uint32_t baroReferenceSamples;
  uint32_t lastTofTimestamp;
  uint32_t lastBaroSampleTick;
  uint32_t lastBaroCorrectionTick;
  uint32_t lastTofCorrectionTick;
  uint32_t groundMotorsOffSinceTick;
  uint32_t flightStartTick;
  uint32_t rejectedMeasurements;
} robustAltitudeState_t;

static robustAltitudeState_t robust;
static volatile bool relativeHeightResetRequested;

static float clampf(float value, float minValue, float maxValue)
{
  return fminf(maxValue, fmaxf(minValue, value));
}

static float smoothstep01(float edge0, float edge1, float x)
{
  if (edge1 <= edge0) {
    return (x >= edge1) ? 1.0f : 0.0f;
  }
  const float u = clampf((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
  return u * u * (3.0f - 2.0f * u);
}

void positionEstimatorAltitudeConfigureSensors(bool hasBaro, bool hasTof)
{
  const uint32_t now = xTaskGetTickCount();
  robust = (robustAltitudeState_t){
    .enabled = (hasBaro || hasTof),
    .hasBaro = hasBaro,
    .hasTof = hasTof,
    .onGroundMotorsOff = true,
    .groundMotorsOffSinceTick = now,
  };
}

void positionEstimatorAltitudeEnableRobustFusion(bool enable)
{
  if (!enable) {
    robust = (robustAltitudeState_t){.enabled = false};
    return;
  }
  if (!robust.enabled) {
    positionEstimatorAltitudeConfigureSensors(true, robust.hasTof);
  } else {
    robust.hasBaro = true;
    robust.enabled = true;
  }
}

alt_sensor_cfg_t positionEstimatorAltitudeGetSensorConfig(void)
{
  if (robust.hasBaro && robust.hasTof) {
    return ALT_SENSOR_CFG_BARO_TOF;
  }
  if (robust.hasTof) {
    return ALT_SENSOR_CFG_TOF_ONLY;
  }
  if (robust.hasBaro) {
    return ALT_SENSOR_CFG_BARO_ONLY;
  }
  return ALT_SENSOR_CFG_NONE;
}

bool positionEstimatorAltitudeIsReady(void)
{
  if (!robust.enabled || !robust.initialized || !isfinite(robust.z)) {
    return false;
  }
  if (robust.hasTof && robust.hasBaro) {
    return robust.tofSeen || robust.baroReferenceValid;
  }
  if (robust.hasTof) {
    return robust.tofSeen;
  }
  if (robust.hasBaro) {
    return robust.baroReferenceValid;
  }
  return false;
}

bool positionEstimatorAltitudeIsTofActive(void)
{
  return robust.enabled && robust.hasTof && robust.tofActiveNow;
}

bool positionEstimatorAltitudeIsTofRangeExceeded(void)
{
  return robust.enabled && robust.hasTof && robust.tofRangeExceeded;
}

void positionEstimatorAltitudeNotifyGroundState(bool onGroundMotorsOff)
{
  const uint32_t now = xTaskGetTickCount();
  if (onGroundMotorsOff && !robust.onGroundMotorsOff) {
    robust.groundMotorsOffSinceTick = now;
  } else if (!onGroundMotorsOff && robust.onGroundMotorsOff) {
    robust.flightStartTick = now;
  }
  robust.onGroundMotorsOff = onGroundMotorsOff;
}

bool positionEstimatorAltitudeBarometerIsPrimary(void)
{
  return robust.enabled && robust.hasBaro && robust.baroReferenceValid &&
         !robust.tofActiveNow;
}

bool positionEstimatorAltitudeGetRelativeHeight(float *heightMeters)
{
  if (heightMeters == NULL || !robust.enabled || !robust.initialized ||
      !isfinite(robust.z)) {
    return false;
  }
  if (!robust.hasTof && !robust.baroReferenceValid) {
    return false;
  }

  *heightMeters = robust.z;
  return true;
}

bool positionEstimatorAltitudeGetFilteredBaroRelative(float *heightMeters)
{
  if (heightMeters == NULL || !robust.enabled ||
      !robust.baroReferenceValid || !robust.baroRelativeValid ||
      !isfinite(robust.filteredBaroRelative)) {
    return false;
  }

  *heightMeters = robust.filteredBaroRelative;
  return true;
}

void positionEstimatorAltitudeRequestRelativeReset(void)
{
  relativeHeightResetRequested = true;
}

static void kalmanInitialize(float initialHeight)
{
  robust.z = initialHeight;
  robust.vz = 0.0f;
  robust.accBias = 0.0f;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      robust.covariance[i][j] = 0.0f;
    }
  }
  robust.covariance[0][0] = 0.02f;
  robust.covariance[1][1] = 0.16f;
  robust.covariance[2][2] = 0.01f;
  robust.initialized = true;
}

static void kalmanPredict(float acceleration, float dt)
{
  if (!isfinite(acceleration) || !isfinite(dt) || dt <= 0.0f || dt > 0.05f) {
    return;
  }
  const float dt2 = dt * dt;
  const float correctedAcc = acceleration - robust.accBias;
  robust.z += robust.vz * dt + 0.5f * correctedAcc * dt2;
  robust.vz += correctedAcc * dt;

  /* In Single-ToF out-of-range hold/recovery, gently damp unbounded double-integrated
   * IMU velocity drift while freezing accBias so recovery descent stays controlled. */
  if (robust.hasTof && !robust.hasBaro && robust.tofRangeExceeded &&
      !robust.onGroundMotorsOff) {
    robust.vz *= (1.0f - clampf(0.30f * dt, 0.0f, 0.05f));
  }

  const float f[3][3] = {
    {1.0f, dt, -0.5f * dt2},
    {0.0f, 1.0f, -dt},
    {0.0f, 0.0f, 1.0f},
  };
  float fp[3][3] = {{0}};
  float predicted[3][3] = {{0}};

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      for (int k = 0; k < 3; k++) {
        fp[i][j] += f[i][k] * robust.covariance[k][j];
      }
    }
  }
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      for (int k = 0; k < 3; k++) {
        predicted[i][j] += fp[i][k] * f[j][k];
      }
    }
  }

  /* Loop-rate-invariant continuous-time white-noise process covariance Q:
   * Q_zz = Sa*dt^3/3, Q_zvz = Sa*dt^2/2, Q_vzvz = Sa*dt */
  const float q00 = KALMAN_ACCEL_PSD * (dt2 * dt) * (1.0f / 3.0f);
  const float q01 = KALMAN_ACCEL_PSD * dt2 * 0.5f;
  const float q11 = KALMAN_ACCEL_PSD * dt;
  predicted[0][0] += q00;
  predicted[0][1] += q01;
  predicted[1][0] += q01;
  predicted[1][1] += q11;
  if (!(robust.hasTof && !robust.hasBaro && robust.tofRangeExceeded)) {
    predicted[2][2] += KALMAN_ACCEL_BIAS_NOISE * KALMAN_ACCEL_BIAS_NOISE * dt;
  }
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      robust.covariance[i][j] = clampf(predicted[i][j], -25.0f, 25.0f);
    }
  }
  robust.vz = clampf(robust.vz, -4.0f, 4.0f);
}

static bool kalmanCorrectAltitude(float measurement, float variance,
                                  bool allowBiasUpdate, float vzGainScale,
                                  float huberSigma, float huberGateMin,
                                  float huberWeightMin,
                                  float *innovationOut)
{
  if (!isfinite(measurement) || !isfinite(variance) || variance <= 0.0f) {
    return false;
  }
  const float innovation = measurement - robust.z;
  float effVariance = variance;
  float innovationVariance = robust.covariance[0][0] + effVariance;
  if (innovationOut) {
    *innovationOut = innovation;
  }
  if (!isfinite(innovationVariance) || innovationVariance <= 1e-7f) {
    robust.rejectedMeasurements++;
    return false;
  }

  /* True convex linear-tail Huber M-estimator:
   * bounds single-sample innovation magnitude to +-gate (weight = gate/|innov|,
   * never redescending 1/innov^2!) so step disturbances don't kick velocity while
   * large true altitude excursions always converge monotonically without lockout. */
  const float gate = fmaxf(huberSigma * sqrtf(innovationVariance), huberGateMin);
  float huberWeight = 1.0f;
  if (fabsf(innovation) > gate) {
    robust.rejectedMeasurements++;
    huberWeight = gate / fabsf(innovation);
  }

  const float rEff = effVariance / fmaxf(huberWeight, huberWeightMin);
  const float sEff = robust.covariance[0][0] + rEff;
  const float gain[3] = {
    robust.covariance[0][0] / sEff,
    (robust.covariance[1][0] / sEff) * clampf(vzGainScale, 0.0f, 1.0f),
    (allowBiasUpdate && huberWeight > 0.85f) ? (robust.covariance[2][0] / sEff) : 0.0f,
  };

  robust.z += gain[0] * innovation;
  robust.vz += gain[1] * innovation;
  robust.accBias += gain[2] * innovation;

  /* Exact Joseph-form covariance update: P+ = (I - K*H)*P*(I - K*H)^T + K*R_eff*K^T
   * Guarantees symmetry and positive-definiteness even when gain[2] == 0. */
  const float ikh[3][3] = {
    {1.0f - gain[0], 0.0f, 0.0f},
    {-gain[1],       1.0f, 0.0f},
    {-gain[2],       0.0f, 1.0f},
  };
  float tmp[3][3] = {{0}};
  float nextP[3][3] = {{0}};
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      for (int k = 0; k < 3; k++) {
        tmp[i][j] += ikh[i][k] * robust.covariance[k][j];
      }
    }
  }
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      for (int k = 0; k < 3; k++) {
        nextP[i][j] += tmp[i][k] * ikh[j][k];
      }
      nextP[i][j] += gain[i] * rEff * gain[j];
    }
  }
  for (int i = 0; i < 3; i++) {
    if (nextP[i][i] < 1e-6f) {
      nextP[i][i] = 1e-6f;
    }
    robust.covariance[i][i] = clampf(nextP[i][i], 1e-6f, 25.0f);
    for (int j = i + 1; j < 3; j++) {
      const float sym = clampf(0.5f * (nextP[i][j] + nextP[j][i]), -25.0f, 25.0f);
      robust.covariance[i][j] = sym;
      robust.covariance[j][i] = sym;
    }
  }
  robust.vz = clampf(robust.vz, -4.0f, 4.0f);
  robust.accBias = clampf(robust.accBias, -KALMAN_ACCEL_BIAS_MAX, KALMAN_ACCEL_BIAS_MAX);
  return true;
}

static void updateBaroReference(float asl)
{
  robust.baroReferenceSamples++;
  const float delta = asl - robust.baroReferenceMean;
  robust.baroReferenceMean += delta / (float)robust.baroReferenceSamples;
  const float delta2 = asl - robust.baroReferenceMean;
  robust.baroReferenceM2 += delta * delta2;

  if (robust.baroReferenceSamples < BARO_REFERENCE_SAMPLES) {
    return;
  }

  robust.baroReferenceVariance = robust.baroReferenceM2 /
      (float)(robust.baroReferenceSamples - 1U);
  if (robust.baroReferenceVariance <= BARO_REFERENCE_MAX_VARIANCE) {
    robust.baroReference = robust.baroReferenceMean;
    robust.baroReferenceValid = true;
    robust.baroRelativeValid = true;
    robust.filteredBaroRelative = 0.0f;
  } else {
    robust.rejectedMeasurements++;
    robust.baroReferenceSamples = 0;
    robust.baroReferenceMean = 0.0f;
    robust.baroReferenceM2 = 0.0f;
  }
}

static void positionEstimateInternal(state_t* estimate, const sensorData_t* sensorData, const tofMeasurement_t* tofMeasurement, float dt, uint32_t tick, struct selfState_s* state);
static void positionUpdateVelocityInternal(float accWZ, float dt, struct selfState_s* state);

void positionEstimate(state_t* estimate, const sensorData_t* sensorData, const tofMeasurement_t* tofMeasurement, float dt, uint32_t tick) {
  positionEstimateInternal(estimate, sensorData, tofMeasurement, dt, tick, &state);
}

void positionUpdateVelocity(float accWZ, float dt) {
  if (robust.enabled) {
    const float acceleration = accWZ * G_ACCEL;
    robust.lastAcc = acceleration;
    if (robust.initialized) {
      kalmanPredict(acceleration, dt);
    }
    return;
  }
  positionUpdateVelocityInternal(accWZ, dt, &state);
}

static void positionEstimateInternal(state_t* estimate, const sensorData_t* sensorData, const tofMeasurement_t* tofMeasurement, float dt, uint32_t tick, struct selfState_s* state) {
  (void)tick;
  if (robust.enabled) {
    const uint32_t now = xTaskGetTickCount();
    const float tiltCosine = cosf(estimate->attitude.roll * DEG_TO_RAD_F) *
                             cosf(estimate->attitude.pitch * DEG_TO_RAD_F);
    /* Accept >= 0.0f so VL53L1X near-field floor measurements (0..30 mm) anchor
     * pre-takeoff ground height and touchdown flare cleanly in ALTHOLD_MODE. */
    const bool tofFresh = robust.hasTof &&
                          tofMeasurement != NULL &&
                          tofMeasurement->timestamp != 0 &&
                          (now - tofMeasurement->timestamp) <= M2T(TOF_FRESH_TIMEOUT_MS) &&
                          isfinite(tofMeasurement->distance) &&
                          tofMeasurement->distance >= 0.0f &&
                          tofMeasurement->distance < TOF_VALID_MAX_M &&
                          tiltCosine > 0.52f;
    const bool baroValid = robust.hasBaro &&
                           isfinite(sensorData->baro.asl) &&
                           sensorData->baro.pressure > 300.0f &&
                           sensorData->baro.pressure < 1200.0f;
    const bool baroNew = baroValid &&
                         (sensorData->baro.asl != robust.lastBaroAsl ||
                          robust.lastBaroSampleTick == 0U ||
                          (now - robust.lastBaroSampleTick) >= M2T(160));

    const bool quietSettledGround =
        robust.onGroundMotorsOff &&
        ((now - robust.groundMotorsOffSinceTick) >= M2T(GROUND_SETTLE_DELAY_MS));

    if (baroNew) {
      robust.lastBaroAsl = sensorData->baro.asl;
      robust.lastBaroSampleTick = now;
      if (!robust.baroReferenceValid) {
        updateBaroReference(sensorData->baro.asl);
        if (robust.baroReferenceValid && tofFresh) {
          robust.baroReference = sensorData->baro.asl - (tofMeasurement->distance * tiltCosine);
        }
      } else if (quietSettledGround) {
        /* Continuously track ambient pressure / PCB thermal warm-up drift while
         * motors are OFF on the ground; locks immediately when motors spin. */
        const float gndTargetHeight = tofFresh ? (tofMeasurement->distance * tiltCosine) : 0.0f;
        const float targetRef = sensorData->baro.asl - gndTargetHeight;
        const float diff = clampf(targetRef - robust.baroReference, -0.40f, 0.40f);
        robust.baroReference += 0.10f * diff;
      }
    }

    if (relativeHeightResetRequested) {
      relativeHeightResetRequested = false;
      const float initZ = tofFresh ? (tofMeasurement->distance * tiltCosine) : 0.0f;
      if (baroValid) {
        robust.baroReference = sensorData->baro.asl - initZ;
        robust.baroReferenceValid = true;
        robust.baroRelativeValid = true;
        robust.filteredBaroRelative = initZ;
      }
      kalmanInitialize(initZ);
    }

    if (tofFresh) {
      robust.tofSeen = true;
      robust.correctedTof = tofMeasurement->distance * tiltCosine;
      const float noiseConfidence = clampf(
          1.0f - tofMeasurement->stdDev / TOF_CONFIDENCE_STDDEV_SCALE,
          0.0f, 1.0f);
      robust.tofConfidence = noiseConfidence * clampf(tiltCosine, 0.0f, 1.0f);
    }

    if (!robust.initialized) {
      if (tofFresh) {
        kalmanInitialize(robust.correctedTof);
        if (baroValid && robust.baroReferenceValid) {
          robust.baroReference = sensorData->baro.asl - robust.correctedTof;
        }
      } else if (robust.baroReferenceValid) {
        kalmanInitialize(0.0f);
      }
    }

    const float refHeight = robust.initialized ? fmaxf(0.0f, robust.z) :
                            (tofFresh ? robust.correctedTof : 0.0f);
    const float wBaroDomain = smoothstep01(TOF_DOMINANT_TOP_M, TOF_HANDOFF_TOP_M, refHeight);

    const bool tofRecentlyUpdated =
        robust.tofSeen &&
        ((now - robust.lastTofCorrectionTick) <= M2T(TOF_ACTIVE_TIMEOUT_MS));
    const bool tofReliableInDomain =
        (tofFresh || tofRecentlyUpdated) &&
        (robust.correctedTof < TOF_HANDOFF_TOP_M) &&
        (robust.tofConfidence >= TOF_HIGH_CONFIDENCE_THRESHOLD || robust.correctedTof <= 0.08f);

    robust.tofActiveNow = robust.hasTof && tofReliableInDomain;

    /* Detect high-altitude ToF range ceiling exceedance (VL53L1X I2C polling is healthy,
     * aircraft is airborne at elevated height, and ToF stops yielding valid returns). */
    bool rangeExceeded = false;
    if (robust.hasTof && !robust.onGroundMotorsOff && robust.initialized) {
      zranger2_diag_t tofDiag = {0};
      zRanger2GetDiag(&tofDiag);
      const bool i2cAlive = tofDiag.measurementOk &&
          tofDiag.lastPollTick != 0U &&
          (now - (uint32_t)tofDiag.lastPollTick) <= M2T(300);
      const bool validStale =
          (robust.lastTofCorrectionTick == 0U) ||
          ((now - robust.lastTofCorrectionTick) > M2T(200));
      if (i2cAlive && !tofFresh && validStale &&
          (robust.z >= 1.05f || robust.correctedTof >= 1.15f || tofDiag.rawStatus != 0U)) {
        rangeExceeded = true;
      }
    }
    robust.tofRangeExceeded = rangeExceeded;

    if (!robust.hasTof) {
      robust.fusionMode = FUSION_MODE_BARO_ONLY;
    } else if (robust.hasBaro && robust.baroReferenceValid) {
      if (tofReliableInDomain && wBaroDomain < 0.15f) {
        robust.fusionMode = FUSION_MODE_TOF_PRIORITY;
      } else if (tofFresh && wBaroDomain < 0.95f) {
        robust.fusionMode = FUSION_MODE_BLENDED;
      } else {
        robust.fusionMode = FUSION_MODE_BARO_PRIORITY;
      }
    } else {
      robust.fusionMode = rangeExceeded ? FUSION_MODE_TOF_OOR_HOLD : FUSION_MODE_TOF_PRIORITY;
    }

    if (robust.initialized) {
      if (tofFresh && tofMeasurement->timestamp != robust.lastTofTimestamp) {
        robust.lastTofCorrectionTick = now;
        robust.lastTofTimestamp = tofMeasurement->timestamp;
        const float baseStd = fmaxf(tofMeasurement->stdDev, 0.010f) /
                              fmaxf(tiltCosine, 0.60f);
        float effTofStd = baseStd;
        if (robust.hasBaro && robust.baroReferenceValid) {
          /* Smoothly hand authority from ToF over to Baro across [1.15m .. 1.95m]. */
          effTofStd *= (1.0f + 5.5f * wBaroDomain);
        }
        if (robust.tofConfidence < TOF_HIGH_CONFIDENCE_THRESHOLD &&
            robust.correctedTof > 0.08f) {
          effTofStd *= 3.0f;
        }
        const float tofVariance = fmaxf(effTofStd * effTofStd, KALMAN_TOF_MIN_VARIANCE);
        kalmanCorrectAltitude(robust.correctedTof, tofVariance, true, 1.0f,
                              KALMAN_TOF_HUBER_SIGMA, KALMAN_TOF_HUBER_GATE_MIN,
                              KALMAN_TOF_HUBER_WEIGHT_MIN,
                              &robust.tofInnovation);
        robust.tofActiveNow = (robust.correctedTof < TOF_HANDOFF_TOP_M);
      }

      if (baroNew && robust.baroReferenceValid) {
        robust.lastBaroCorrectionTick = now;

        /* Online free-air Baro-to-ToF reference offset alignment (0.25m .. 1.60m):
         * continuously cancels barometer thermal & ambient pressure drift above the
         * near-ground propwash cushion so transitions across 1.95m are 100% bumpless. */
        if (robust.hasTof && tofFresh && !robust.onGroundMotorsOff &&
            robust.correctedTof >= 0.22f &&
            robust.correctedTof <= 1.85f &&
            robust.tofConfidence >= TOF_HIGH_CONFIDENCE_THRESHOLD &&
            fabsf(robust.vz) < 0.65f &&
            tiltCosine > 0.88f) {
          const float targetRef = sensorData->baro.asl - robust.z;
          const float refErr = clampf(targetRef - robust.baroReference, -0.60f, 0.60f);
          const float alignAlpha = 0.16f * (1.0f - 0.55f * wBaroDomain);
          robust.baroReference += alignAlpha * refErr;
        }

        float rawBaroRel = sensorData->baro.asl - robust.baroReference;
        /* Rotor ground-effect high-pressure cushion during idle/spinup/liftoff (<650ms or z<0.12m)
         * depresses baro ASL below ground reference (rawBaroRel < 0); clamp negative cushion dip
         * so spinning props on the floor never inject fake -1.8 m/s downward Kalman velocity. */
        if (!robust.hasTof && !robust.onGroundMotorsOff &&
            rawBaroRel < 0.0f &&
            (robust.z < 0.14f || (now - robust.flightStartTick) < M2T(800))) {
          rawBaroRel = 0.0f;
        }
        if (!robust.baroRelativeValid) {
          robust.filteredBaroRelative = rawBaroRel;
          robust.baroRelativeValid = true;
        } else {
          robust.filteredBaroRelative += 0.35f * (rawBaroRel - robust.filteredBaroRelative);
        }

        const float baseBaroStd =
            fmaxf(sqrtf(fmaxf(robust.baroReferenceVariance, 0.0f)), 0.15f);
        float effBaroStd = baseBaroStd;
        bool allowBaroBiasUpdate = !robust.onGroundMotorsOff;

        const bool inPropwashCushion =
            !robust.onGroundMotorsOff &&
            ((robust.z < BARO_NEAR_GROUND_CUSHION_M) ||
             ((now - robust.flightStartTick) < M2T(650)));

        if (robust.hasTof && (tofFresh || tofRecentlyUpdated)) {
          if (inPropwashCushion) {
            effBaroStd = 0.95f;
            allowBaroBiasUpdate = false;
          } else {
            /* Low weight below 1.15m (4.2x std), smooth blend to 1.0x std at >=1.95m. */
            effBaroStd = baseBaroStd * (4.2f - 3.2f * wBaroDomain);
            allowBaroBiasUpdate = (!robust.onGroundMotorsOff && wBaroDomain > 0.35f);
          }
        } else if (!robust.hasTof) {
          if (posholdRuntimeIsLandingProtectionActive()) {
            /* Single-Baro landing ground-effect guard: descending into a floor or raised
             * table builds a high-pressure cushion (false negative baro dZ/dt); downweight
             * baro so gravity-compensated IMU accWZ measures true inertial Vz stall. */
            effBaroStd = 0.45f;
            allowBaroBiasUpdate = false;
          } else if (!robust.onGroundMotorsOff) {
            /* Smoothly taper near-ground propwash cushion (0.05..0.30m / 200..650ms)
             * with no abrupt stdDev cliff that can kick estimated z/vz during climbout. */
            const float zCushion = 1.0f - smoothstep01(0.05f, 0.30f, fmaxf(0.0f, robust.z));
            const uint32_t flightMs = T2M(now - robust.flightStartTick);
            const float tCushion = 1.0f - smoothstep01(200.0f, 650.0f, (float)flightMs);
            const float cushionFrac = fmaxf(zCushion, tCushion);
            effBaroStd = baseBaroStd * (1.0f + 0.9f * cushionFrac);
            allowBaroBiasUpdate = (flightMs >= 600U && robust.z >= 0.18f);
          }
        }

        float baroVzScale = 1.0f;
        if (!robust.hasTof && posholdRuntimeIsLandingProtectionActive() &&
            (rawBaroRel - robust.z) < 0.0f) {
          /* Shield downward Vz estimate from ground-effect high-pressure buildup
           * right above a floor or raised table so descent does not stall early. */
          baroVzScale = 0.15f;
        }
        const float baroVariance =
            fmaxf(effBaroStd * effBaroStd, KALMAN_BARO_MIN_VARIANCE);
        kalmanCorrectAltitude(rawBaroRel, baroVariance, allowBaroBiasUpdate, baroVzScale,
                              KALMAN_BARO_HUBER_SIGMA, KALMAN_BARO_HUBER_GATE_MIN,
                              KALMAN_BARO_HUBER_WEIGHT_MIN,
                              &robust.baroInnovation);
      }

      if (quietSettledGround) {
        /* Decay residual vertical accBias on quiet motor-off ground at a rate-invariant
         * time constant while sensfusion6 tracks stationary baseZacc directly. */
        const float safeDt = clampf(dt, 0.002f, 0.05f);
        robust.accBias *= (1.0f - clampf(2.0f * safeDt, 0.0f, 0.20f));
        if (!robust.hasTof) {
          robust.z *= (1.0f - clampf(4.0f * safeDt, 0.0f, 0.25f));
          robust.vz *= (1.0f - clampf(10.0f * safeDt, 0.0f, 0.35f));
          if (fabsf(robust.z) < 0.002f) robust.z = 0.0f;
          if (fabsf(robust.vz) < 0.002f) robust.vz = 0.0f;
        }
      } else if (!robust.hasTof && robust.z < -0.05f) {
        /* Prevent ground-effect high-pressure dome from dragging z/vz deep negative. */
        robust.z = -0.05f;
        if (robust.vz < 0.0f) {
          robust.vz = 0.0f;
        }
      } else if (robust.hasTof && robust.z < 0.0f) {
        robust.z = 0.0f;
        if (robust.vz < 0.0f) {
          robust.vz = 0.0f;
        }
      }
    }

    estimate->position.x = 0.0f;
    estimate->position.y = 0.0f;
    estimate->position.z = robust.z;
    estimate->velocity.z = robust.vz;
    state->estimatedZ = robust.z;
    state->estimatedVZ = robust.vz;
    state->velocityZ = robust.vz;
    return;
  }

  float filteredZ;
  static float prev_estimatedZ = 0;
  static bool surfaceFollowingMode = false;

  const uint32_t MAX_SAMPLE_AGE = M2T(50);

  uint32_t now = xTaskGetTickCount();
  bool isSampleUseful = ((now - tofMeasurement->timestamp) <= MAX_SAMPLE_AGE);

  if (isSampleUseful) {
    surfaceFollowingMode = true;
  }

  if (surfaceFollowingMode) {
    if (isSampleUseful) {
      filteredZ = (state->estAlphaZrange       ) * state->estimatedZ +
                  (1.0f - state->estAlphaZrange) * tofMeasurement->distance;
      state->estimatedZ = filteredZ + (state->velocityFactor * state->velocityZ * dt);
    }
  } else {
    if (state->estimatedZ == 0.0f) {
      filteredZ = sensorData->baro.asl;
    } else {
      filteredZ = (state->estAlphaAsl       ) * state->estimatedZ +
                  (1.0f - state->estAlphaAsl) * sensorData->baro.asl;
    }
    state->estimatedZ = filteredZ + (state->velocityFactor * state->velocityZ * dt);
  }

  estimate->position.x = 0.0f;
  estimate->position.y = 0.0f;
  estimate->position.z = state->estimatedZ;
  estimate->velocity.z = (state->estimatedZ - prev_estimatedZ) / dt;
  state->estimatedVZ = estimate->velocity.z;
  prev_estimatedZ = state->estimatedZ;
}

static void positionUpdateVelocityInternal(float accWZ, float dt, struct selfState_s* state) {
  state->velocityZ += deadband(accWZ, state->vAccDeadband) * dt * G_ACCEL;
  state->velocityZ *= state->velZAlpha;
}

LOG_GROUP_START(posEstAlt)
LOG_ADD(LOG_FLOAT, estimatedZ, &state.estimatedZ)
LOG_ADD(LOG_FLOAT, estVZ, &state.estimatedVZ)
LOG_ADD(LOG_FLOAT, velocityZ, &state.velocityZ)
LOG_ADD(LOG_FLOAT, robustBias, &robust.accBias)
LOG_ADD(LOG_UINT32, robustReject, &robust.rejectedMeasurements)
LOG_ADD(LOG_FLOAT, baroRefVar, &robust.baroReferenceVariance)
LOG_ADD(LOG_UINT32, baroRefCnt, &robust.baroReferenceSamples)
LOG_ADD(LOG_FLOAT, tofVertical, &robust.correctedTof)
LOG_ADD(LOG_FLOAT, tofConf, &robust.tofConfidence)
LOG_ADD(LOG_FLOAT, baroInnov, &robust.baroInnovation)
LOG_ADD(LOG_FLOAT, tofInnov, &robust.tofInnovation)
LOG_ADD(LOG_FLOAT, kalmanPz, &robust.covariance[0][0])
LOG_ADD(LOG_FLOAT, kalmanPvz, &robust.covariance[1][1])
LOG_ADD(LOG_UINT8, fusionMode, &robust.fusionMode)
LOG_GROUP_STOP(posEstAlt)

PARAM_GROUP_START(posEstAlt)
PARAM_ADD(PARAM_FLOAT, estAlphaAsl, &state.estAlphaAsl)
PARAM_ADD(PARAM_FLOAT, estAlphaZr, &state.estAlphaZrange)
PARAM_ADD(PARAM_FLOAT, velFactor, &state.velocityFactor)
PARAM_ADD(PARAM_FLOAT, velZAlpha, &state.velZAlpha)
PARAM_ADD(PARAM_FLOAT, vAccDeadband, &state.vAccDeadband)
PARAM_GROUP_STOP(posEstAlt)
