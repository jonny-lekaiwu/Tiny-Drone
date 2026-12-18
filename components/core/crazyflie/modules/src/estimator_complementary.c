/**
 * ,---------,       ____  _ __
 * |  ,-^-,  |      / __ )(_) /_______________ _____  ___
 * | (  O  ) |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * | / ,--´  |    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *    +------`   /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2019 Bitcraze AB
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
 * estimator_complementary.c - a complementary estimator
 */

#include <math.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "stabilizer.h"
#include "estimator_complementary.h"
#include "sensfusion6.h"
#include "position_estimator.h"
#include "sensors.h"
#include "stabilizer_types.h"
#include "static_mem.h"
#include "crtp_commander.h"
#include "poshold_state.h"
#include "num.h"
#include "usec_time.h"

#define ATTITUDE_UPDATE_RATE RATE_250_HZ
#define ATTITUDE_UPDATE_DT (1.0f / ATTITUDE_UPDATE_RATE)

#define COMP_ATTITUDE_UPDATE_RATE RATE_500_HZ
#define COMP_ATTITUDE_UPDATE_DT   (1.0f / COMP_ATTITUDE_UPDATE_RATE)

#define POS_UPDATE_RATE RATE_100_HZ
#define POS_UPDATE_DT (1.0f / POS_UPDATE_RATE)

#define COMP_ACC_SCALE_SETTLE_TICKS  240U
#define COMP_GYRO_GND_QUIET_DPS      3.5f
#define COMP_GYRO_BIAS_MAX_DPS       3.5f
#define COMP_GYRO_GND_TAU_S          0.50f
#define COMP_GRAVITY_MPS2            9.81f
/* Keep neutral horizontal accel bias across all airframes (matching proven main);
 * avoids single-unit tilt offset on flat ground across different hardware units. */
#define ALTHOLD_BARO_BASE_ACC_BIAS_X (0.0f)
#define ALTHOLD_DECK_BASE_ACC_BIAS_X (0.0f)
#define ALTHOLD_BASE_ACC_BIAS_Y      (0.0f)

static bool latestTofMeasurement(tofMeasurement_t* tofMeasurement);

// Measurements of TOF from laser sensor
#define TOF_QUEUE_LENGTH (1)
static xQueueHandle tofDataQueue;
STATIC_MEM_QUEUE_ALLOC(tofDataQueue, TOF_QUEUE_LENGTH, sizeof(tofMeasurement_t));

static Axis3f gyroAccum;
static Axis3f accAccum;
static uint32_t imuAccumCount = 0U;
static uint32_t postCalibTicks = 0U;
static bool postCalibResetDone = false;
static bool postCalibGravityAligned = false;
static bool compGndGyroBiasSeeded = false;
static Axis3f compGndGyroBiasDegS;
static uint64_t lastStabAttUs = 0ULL;
static uint64_t lastStabPosUs = 0ULL;
static uint64_t lastCompAttUs = 0ULL;
static uint64_t lastCompPosUs = 0ULL;
static uint32_t lastDispatchedTofTs = 0U;

static float measureClampedDtSec(uint64_t *lastUs, float defaultDt,
                                 float minDt, float maxDt, uint64_t staleUs)
{
  const uint64_t nowUs = usecTimestamp();
  float dt = defaultDt;
  if (*lastUs != 0ULL && nowUs > *lastUs) {
    const uint64_t elapsedUs = nowUs - *lastUs;
    if (elapsedUs <= staleUs) {
      dt = constrain((float)elapsedUs * 1e-6f, minDt, maxDt);
    }
  }
  *lastUs = nowUs;
  return dt;
}

void altholdEstimatorGetGndGyroBias(float *bxDegS, float *byDegS, float *bzDegS)
{
  const bool valid = postCalibResetDone && compGndGyroBiasSeeded;
  if (bxDegS) *bxDegS = valid ? compGndGyroBiasDegS.x : 0.0f;
  if (byDegS) *byDegS = valid ? compGndGyroBiasDegS.y : 0.0f;
  if (bzDegS) *bzDegS = valid ? compGndGyroBiasDegS.z : 0.0f;
}

void estimatorComplementaryInit(void)
{
  tofDataQueue = STATIC_MEM_QUEUE_CREATE(tofDataQueue);
  gyroAccum = (Axis3f){.axis = {0}};
  accAccum = (Axis3f){.axis = {0}};
  imuAccumCount = 0U;
  postCalibTicks = 0U;
  postCalibResetDone = false;
  postCalibGravityAligned = false;
  compGndGyroBiasSeeded = false;
  compGndGyroBiasDegS = (Axis3f){.axis = {0}};
  lastStabAttUs = 0ULL;
  lastStabPosUs = 0ULL;
  lastCompAttUs = 0ULL;
  lastCompPosUs = 0ULL;
  lastDispatchedTofTs = 0U;

  sensfusion6Init();
}

bool estimatorComplementaryTest(void)
{
  bool pass = true;

  pass &= sensfusion6Test();

  return pass;
}

void estimatorComplementary(state_t *state, sensorData_t *sensorData, control_t *control, const uint32_t tick)
{
  (void)control;
  sensorsAcquire(sensorData, tick); // Read sensors at full rate (1000Hz)

  /* Strict mode isolation: STABILIZE_MODE (and any non-ALTHOLD mode) runs the
   * original 250 Hz-gated complementary estimator using real elapsed wall-clock dt. */
  if (get_flight_mode() != ALTHOLD_MODE) {
    if (RATE_DO_EXECUTE(ATTITUDE_UPDATE_RATE, tick)) {
      const float realAttDt = measureClampedDtSec(
          &lastStabAttUs, ATTITUDE_UPDATE_DT, 0.002f, 0.025f, 80000ULL);
      sensfusion6UpdateQ(sensorData->gyro.x, sensorData->gyro.y, sensorData->gyro.z,
                         sensorData->acc.x, sensorData->acc.y, sensorData->acc.z,
                         realAttDt);

      // Save attitude, adjusted for the legacy CF2 body coordinate system
      sensfusion6GetEulerRPY(&state->attitude.roll, &state->attitude.pitch, &state->attitude.yaw);

      // Save quaternion, hopefully one day this could be used in a better controller.
      // Note that this is not adjusted for the legacy coordinate system
      sensfusion6GetQuaternion(
        &state->attitudeQuaternion.x,
        &state->attitudeQuaternion.y,
        &state->attitudeQuaternion.z,
        &state->attitudeQuaternion.w);

      state->acc.z = sensfusion6GetAccZWithoutGravity(sensorData->acc.x,
                                                      sensorData->acc.y,
                                                      sensorData->acc.z);

      positionUpdateVelocity(state->acc.z, realAttDt);
    }

    if (RATE_DO_EXECUTE(POS_UPDATE_RATE, tick)) {
      tofMeasurement_t tofMeasurement = {0};
      const float realPosDt = measureClampedDtSec(
          &lastStabPosUs, POS_UPDATE_DT, 0.005f, 0.050f, 120000ULL);

      latestTofMeasurement(&tofMeasurement);
      positionEstimate(state, sensorData, &tofMeasurement, realPosDt, tick);
    }
    return;
  }

  /* ALTHOLD_MODE-only 500 Hz boxcar-averaged attitude & horizontal accBias compensation */
  if (isfinite(sensorData->gyro.x) && isfinite(sensorData->gyro.y) && isfinite(sensorData->gyro.z) &&
      isfinite(sensorData->acc.x) && isfinite(sensorData->acc.y) && isfinite(sensorData->acc.z)) {
    gyroAccum.x += sensorData->gyro.x;
    gyroAccum.y += sensorData->gyro.y;
    gyroAccum.z += sensorData->gyro.z;
    accAccum.x += sensorData->acc.x;
    accAccum.y += sensorData->acc.y;
    accAccum.z += sensorData->acc.z;
    imuAccumCount++;
  }

  const bool imuCalibrated = sensorsAreCalibrated();
  if (imuCalibrated) {
    if (postCalibTicks < COMP_ACC_SCALE_SETTLE_TICKS) {
      postCalibTicks++;
    } else if (!postCalibResetDone) {
      sensfusion6ResetCalibration();
      postCalibResetDone = true;
    }
  } else {
    postCalibTicks = 0U;
    postCalibResetDone = false;
    postCalibGravityAligned = false;
    compGndGyroBiasSeeded = false;
  }

  bool posRanThisTick = false;

  if (RATE_DO_EXECUTE(COMP_ATTITUDE_UPDATE_RATE, tick)) {
    const float realAttDt = measureClampedDtSec(
        &lastCompAttUs, COMP_ATTITUDE_UPDATE_DT, 0.001f, 0.020f, 60000ULL);
    Axis3f gyroAvg = sensorData->gyro;
    Axis3f accAvg = sensorData->acc;
    if (imuAccumCount > 0U) {
      const float invN = 1.0f / (float)imuAccumCount;
      gyroAvg.x = gyroAccum.x * invN;
      gyroAvg.y = gyroAccum.y * invN;
      gyroAvg.z = gyroAccum.z * invN;
      accAvg.x = accAccum.x * invN;
      accAvg.y = accAccum.y * invN;
      accAvg.z = accAccum.z * invN;
      gyroAccum = (Axis3f){.axis = {0}};
      accAccum = (Axis3f){.axis = {0}};
      imuAccumCount = 0U;
    }

    if (postCalibResetDone) {
      const alt_sensor_cfg_t altCfg = positionEstimatorAltitudeGetSensorConfig();
      const float accBiasXmps2 =
          (altCfg == ALT_SENSOR_CFG_BARO_ONLY) ? ALTHOLD_BARO_BASE_ACC_BIAS_X
                                               : ALTHOLD_DECK_BASE_ACC_BIAS_X;
      const float accBiasYmps2 = ALTHOLD_BASE_ACC_BIAS_Y;
      accAvg.x -= accBiasXmps2 / COMP_GRAVITY_MPS2;
      accAvg.y -= accBiasYmps2 / COMP_GRAVITY_MPS2;

      const bool motorsOffOnGround =
          (posholdRuntimeGetPhase() == POSHOLD_PHASE_GROUND) &&
          (posholdRuntimeGetArmedIdleRemainMs() == 0U);

      if (!postCalibGravityAligned &&
          motorsOffOnGround &&
          fabsf(gyroAvg.x) < COMP_GYRO_GND_QUIET_DPS &&
          fabsf(gyroAvg.y) < COMP_GYRO_GND_QUIET_DPS) {
        sensfusion6AlignToGravity(accAvg.x, accAvg.y, accAvg.z);
        postCalibGravityAligned = true;
      }

      if (motorsOffOnGround &&
          fabsf(gyroAvg.x) < COMP_GYRO_GND_QUIET_DPS &&
          fabsf(gyroAvg.y) < COMP_GYRO_GND_QUIET_DPS &&
          fabsf(gyroAvg.z) < COMP_GYRO_GND_QUIET_DPS &&
          fabsf(accAvg.x) < 0.20f && fabsf(accAvg.y) < 0.20f &&
          accAvg.z > 0.88f && accAvg.z < 1.12f) {
        if (!compGndGyroBiasSeeded) {
          compGndGyroBiasDegS.x = constrain(gyroAvg.x, -COMP_GYRO_BIAS_MAX_DPS, COMP_GYRO_BIAS_MAX_DPS);
          compGndGyroBiasDegS.y = constrain(gyroAvg.y, -COMP_GYRO_BIAS_MAX_DPS, COMP_GYRO_BIAS_MAX_DPS);
          compGndGyroBiasDegS.z = constrain(gyroAvg.z, -COMP_GYRO_BIAS_MAX_DPS, COMP_GYRO_BIAS_MAX_DPS);
          compGndGyroBiasSeeded = true;
        } else {
          const float alpha = constrain(realAttDt / COMP_GYRO_GND_TAU_S, 0.0f, 0.05f);
          compGndGyroBiasDegS.x = constrain(
              compGndGyroBiasDegS.x + alpha * (gyroAvg.x - compGndGyroBiasDegS.x),
              -COMP_GYRO_BIAS_MAX_DPS, COMP_GYRO_BIAS_MAX_DPS);
          compGndGyroBiasDegS.y = constrain(
              compGndGyroBiasDegS.y + alpha * (gyroAvg.y - compGndGyroBiasDegS.y),
              -COMP_GYRO_BIAS_MAX_DPS, COMP_GYRO_BIAS_MAX_DPS);
          compGndGyroBiasDegS.z = constrain(
              compGndGyroBiasDegS.z + alpha * (gyroAvg.z - compGndGyroBiasDegS.z),
              -COMP_GYRO_BIAS_MAX_DPS, COMP_GYRO_BIAS_MAX_DPS);
        }
        sensfusion6RefineStationaryGround(accAvg.x, accAvg.y, accAvg.z,
                                          constrain(realAttDt / 0.60f, 0.0f, 0.02f));
      }
      gyroAvg.x -= compGndGyroBiasDegS.x;
      gyroAvg.y -= compGndGyroBiasDegS.y;
      gyroAvg.z -= compGndGyroBiasDegS.z;
    }

    sensfusion6UpdateQ(gyroAvg.x, gyroAvg.y, gyroAvg.z,
                       accAvg.x, accAvg.y, accAvg.z,
                       realAttDt);

    sensfusion6GetEulerRPY(&state->attitude.roll, &state->attitude.pitch, &state->attitude.yaw);
    sensfusion6GetQuaternion(
      &state->attitudeQuaternion.x,
      &state->attitudeQuaternion.y,
      &state->attitudeQuaternion.z,
      &state->attitudeQuaternion.w);

    if (postCalibResetDone) {
      state->acc.z = sensfusion6GetAccZWithoutGravity(accAvg.x, accAvg.y, accAvg.z);
      positionUpdateVelocity(state->acc.z, realAttDt);
    } else {
      state->acc.z = 0.0f;
      positionUpdateVelocity(0.0f, realAttDt);
    }

    /* Fuse fresh ToF measurements immediately on arrival (<=4ms latency instead of waiting
     * for the ~47 Hz POS_UPDATE_RATE tick) while still running periodic baro/housekeeping. */
    tofMeasurement_t tofMeasurement = {0};
    const bool hasTofSample = latestTofMeasurement(&tofMeasurement);
    const bool tofArrived = hasTofSample &&
                            tofMeasurement.timestamp != 0U &&
                            tofMeasurement.timestamp != lastDispatchedTofTs;
    if (tofArrived || RATE_DO_EXECUTE(POS_UPDATE_RATE, tick)) {
      if (tofArrived) {
        lastDispatchedTofTs = tofMeasurement.timestamp;
      }
      const float realPosDt = measureClampedDtSec(
          &lastCompPosUs, POS_UPDATE_DT, 0.002f, 0.050f, 120000ULL);
      positionEstimate(state, sensorData, &tofMeasurement, realPosDt, tick);
      posRanThisTick = true;
    }
  }

  if (!posRanThisTick && RATE_DO_EXECUTE(POS_UPDATE_RATE, tick)) {
    tofMeasurement_t tofMeasurement = {0};
    if (latestTofMeasurement(&tofMeasurement) && tofMeasurement.timestamp != 0U) {
      lastDispatchedTofTs = tofMeasurement.timestamp;
    }
    const float realPosDt = measureClampedDtSec(
        &lastCompPosUs, POS_UPDATE_DT, 0.002f, 0.050f, 120000ULL);
    positionEstimate(state, sensorData, &tofMeasurement, realPosDt, tick);
  }
}

static bool latestTofMeasurement(tofMeasurement_t* tofMeasurement) {
  return xQueuePeek(tofDataQueue, tofMeasurement, 0) == pdTRUE;
}

static bool overwriteMeasurement(xQueueHandle queue, void *measurement)
{
  portBASE_TYPE result;
  bool isInInterrupt = false;//(SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk) != 0;

  if (isInInterrupt) {
    portBASE_TYPE xHigherPriorityTaskWoken = pdFALSE;
    result = xQueueOverwriteFromISR(queue, measurement, &xHigherPriorityTaskWoken);
    if(xHigherPriorityTaskWoken == pdTRUE)
    {
      portYIELD();
    }
  } else {
    result = xQueueOverwrite(queue, measurement);
  }
  return (result==pdTRUE);
}


bool estimatorComplementaryEnqueueTOF(const tofMeasurement_t *tof)
{
  // A distance (distance) [m] to the ground along the z_B axis.
  return overwriteMeasurement(tofDataQueue, (void *)tof);
}
