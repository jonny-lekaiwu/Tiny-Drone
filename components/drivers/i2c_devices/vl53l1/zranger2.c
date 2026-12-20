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
 * Copyright (C) 2012 BitCraze AB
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
 * vl53l1x.c: Time-of-flight distance sensor driver
 */


#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "config.h"
#include "system.h"
#include "log.h"
#include "param.h"
#include "range.h"
#include "crtp_commander.h"
#include "i2cdev.h"
#include "zranger2.h"
#include "vl53l1x.h"
#include "cf_math.h"
#define DEBUG_MODULE "ZR2"
#include "debug_cf.h"

// Measurement noise model
static const float expPointA = 2.5f;
static const float expStdA = 0.0025f; // STD at elevation expPointA [m]
static const float expPointB = 4.0f;
static const float expStdB = 0.2f; // STD at elevation expPointB [m]
static float expCoeff;

#define RANGE_OUTLIER_LIMIT 4000 // the measured range is in [mm]

static uint16_t range_last = 0;

static bool isInit;

static VL53L1_Dev_t dev;
static portMUX_TYPE zranger2DiagMux = portMUX_INITIALIZER_UNLOCKED;
static zranger2_diag_t zranger2Diag;

void zRanger2GetDiag(zranger2_diag_t *out)
{
  if (!out) {
    return;
  }
  portENTER_CRITICAL(&zranger2DiagMux);
  *out = zranger2Diag;
  portEXIT_CRITICAL(&zranger2DiagMux);
}

static bool zRanger2GetMeasurementAndRestart(
    VL53L1_Dev_t *dev,
    VL53L1_RangingMeasurementData_t *rangingData)
{
    VL53L1_Error status = VL53L1_ERROR_NONE;
    uint8_t dataReady = 0;

    while (dataReady == 0)
    {
        status = VL53L1_GetMeasurementDataReady(dev, &dataReady);
        if (status != VL53L1_ERROR_NONE) {
            return false;
        }
        vTaskDelay(M2T(1));
    }

    status = VL53L1_GetRangingMeasurementData(dev, rangingData);

    VL53L1_StopMeasurement(dev);
    VL53L1_Error restartStatus = VL53L1_StartMeasurement(dev);

    return status == VL53L1_ERROR_NONE &&
           restartStatus == VL53L1_ERROR_NONE;
}

void zRanger2Init(void)
{
  if (isInit)
    return;

  if (vl53l1xInit(&dev, I2C1_DEV))
  {
    DEBUG_PRINTI("Z-down sensor [OK]\n");
  }
  else
  {
    DEBUG_PRINTW("Z-down sensor [FAIL]\n");
    return;
  }

#if !CONFIG_FREERTOS_UNICORE
  xTaskCreatePinnedToCore(zRanger2Task, ZRANGER2_TASK_NAME, ZRANGER2_TASK_STACKSIZE, NULL, ZRANGER2_TASK_PRI, NULL, 1);
#else
  xTaskCreate(zRanger2Task, ZRANGER2_TASK_NAME, ZRANGER2_TASK_STACKSIZE, NULL, ZRANGER2_TASK_PRI, NULL);
#endif

  // pre-compute constant in the measurement noise model for kalman
  expCoeff = logf(expStdB / expStdA) / (expPointB - expPointA);

  isInit = true;
}

bool zRanger2Test(void)
{
  if (!isInit)
    return false;

  return true;
}

void zRanger2Task(void* arg)
{
  TickType_t lastWakeTime;

  systemWaitStart();

  // Restart sensor
  VL53L1_StopMeasurement(&dev);
  
  VL53L1_SetDistanceMode(&dev, VL53L1_DISTANCEMODE_MEDIUM);
  VL53L1_SetMeasurementTimingBudgetMicroSeconds(&dev, 25000); 

  VL53L1_StartMeasurement(&dev);

  lastWakeTime = xTaskGetTickCount();

  while (1) 
  { 
    vTaskDelayUntil(&lastWakeTime, M2T(25)); 

    VL53L1_RangingMeasurementData_t rangingData;
    bool measurementOk = zRanger2GetMeasurementAndRestart(&dev, &rangingData);
    int16_t rawMm = rangingData.RangeMilliMeter;
    range_last = (rawMm > 0) ? (uint16_t)rawMm : 0U;
    TickType_t nowTick = xTaskGetTickCount();

    const bool strictValid = measurementOk &&
        rangingData.RangeStatus == VL53L1_RANGESTATUS_RANGE_VALID &&
        rawMm > 0 &&
        rawMm < RANGE_OUTLIER_LIMIT;

    portENTER_CRITICAL(&zranger2DiagMux);
    zranger2Diag.rawRangeMm = rawMm;
    zranger2Diag.rawStatus = rangingData.RangeStatus;
    zranger2Diag.measurementOk = measurementOk;
    if (measurementOk) {
      zranger2Diag.lastPollTick = (uint32_t)nowTick;
    }
    if (strictValid) {
      zranger2Diag.lastValidTick = (uint32_t)nowTick;
    }
    portEXIT_CRITICAL(&zranger2DiagMux);

    // Publish and enqueue only valid measurements. Invalid samples must not
    // overwrite the last usable height exposed through rangeGet().
    const uint8_t fmNow = get_flight_mode();
    if (strictValid) {
      rangeSet(rangeDown, range_last / 1000.0f);
      float distance = (float)range_last * 0.001f; // Scale from [mm] to [m]
      float stdDev = expStdA * (1.0f  + expf( expCoeff * (distance - expPointA)));
      rangeEnqueueDownRangeInEstimator(distance, stdDev, nowTick);
    } else if ((fmNow == POSHOLD_MODE || fmNow == ALTHOLD_MODE) &&
               measurementOk &&
               rawMm >= -60 && rawMm <= 60) {
      /* Near-field ground anchor (0..60 mm) for POSHOLD and ALTHOLD (ToF-only / Baro+ToF). */
      float distance = (float)range_last * 0.001f;
      rangeSet(rangeDown, distance);
      rangeEnqueueDownRangeInEstimator(distance, 0.03f, nowTick);
    }
  }
}

static uint8_t disable = 0;
#define PARAM_CORE (1<<5)
#define PARAM_PERSISTENT (1 << 8)
#define PARAM_ADD_CORE(TYPE, NAME, ADDRESS) \
  PARAM_ADD(TYPE | PARAM_CORE, NAME, ADDRESS)

PARAM_GROUP_START(deck)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcZRanger2, &isInit)

PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcZRanger, &disable)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, bcACS37800, &disable)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcActiveMarker, &disable)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcAI, &disable)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcBigQuad, &disable)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, bcCPPM, &disable)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, cpxOverUART2, &disable)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcFlapperDeck, &disable)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, bcGTGPS, &disable)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcLedRing, &disable)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, bcLhTester, &disable)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcLighthouse4, &disable)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, bcLoadcell, &disable)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcDWM1000, &disable)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcLoco, &disable)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcMultiranger, &disable)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, bcOA, &disable)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcServo, &disable)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, bcUSD, &disable)
PARAM_GROUP_STOP(deck)


static uint32_t effect = 0;
static uint32_t neffect = 0;
PARAM_GROUP_START(ring)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_PERSISTENT, effect, &effect)
PARAM_ADD_CORE(PARAM_UINT32 | PARAM_RONLY, neffect, &neffect)
PARAM_GROUP_STOP(ring)
