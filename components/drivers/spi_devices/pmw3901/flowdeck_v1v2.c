/*
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * LPS node firmware.
 *
 * Copyright 2017, Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Foobar is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Foobar.  If not, see <http://www.gnu.org/licenses/>.
 */
/* flowdeck.c: Flow deck driver */
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "pmw3901.h"
#include "flowdeck_v1v2.h"
#include "system.h"
#include "log.h"
#include "param.h"
#include "sleepus.h"
#include "config.h"
#include "stabilizer_types.h"
#include "crtp_commander.h"
#include "poshold_state.h"
#include "estimator.h"
#include "cf_math.h"
#define DEBUG_MODULE "FLOW"
#include "debug_cf.h"

#define AVERAGE_HISTORY_LENGTH 4
#define OULIER_LIMIT 100
#define LP_CONSTANT 0.8f
//#define USE_LP_FILTER
//#define USE_MA_SMOOTHING

#if defined(USE_MA_SMOOTHING)
static struct {
    float32_t averageX[AVERAGE_HISTORY_LENGTH];
    float32_t averageY[AVERAGE_HISTORY_LENGTH];
    size_t ptr;
} pixelAverages;
#endif

float dpixelx_previous = 0;
float dpixely_previous = 0;

static uint8_t outlierCount = 0;
static float stdFlow = 2.0f;
static uint64_t posholdLastEnqueuedFlowUs = 0ULL;
static uint8_t posholdZeroFlowStreak = 0U;
static float posholdSubpixelAccumDt = 0.0f;

#define POSHOLD_FLOW_STD_BASE_XY      1.65f
#define POSHOLD_FLOW_ZERO_STD_ADD     0.95f

static bool isInit1 = false;
static bool isInit2 = false;

motionBurst_t currentMotion;
static portMUX_TYPE flowDiagMux = portMUX_INITIALIZER_UNLOCKED;
static flowdeck_diag_t flowDiag;

void flowdeckGetDiag(flowdeck_diag_t *out)
{
    if (!out) {
        return;
    }
    portENTER_CRITICAL(&flowDiagMux);
    *out = flowDiag;
    portEXIT_CRITICAL(&flowDiagMux);
}

// Disables pushing the flow measurement in the EKF
static bool useFlowDisabled = false;

// Turn on adaptive standard deviation for the kalman filter (1:1 Crazyflie default: false, fixed 2.0f)
static bool useAdaptiveStd = false;

// Set standard deviation flow 
// (will not work if useAdaptiveStd is on)
static float flowStdFixed = 2.0f;

#define NCS_PIN CONFIG_SPI_PIN_CS0


static void flowdeckTask(void *param)
{
    systemWaitStart();
    initUsecTimer();
    uint64_t lastTime  = usecTimestamp();

    while (1) {
// if task watchdog triggered,flow frequency should set lower
        if (get_flight_mode() == POSHOLD_MODE) {
            vTaskDelay(pdMS_TO_TICKS(10));
        } else {
#if CONFIG_FREERTOS_UNICORE
            vTaskDelay(10);
#else
            vTaskDelay(5);
#endif
        }

        pmw3901ReadMotion(NCS_PIN, &currentMotion);
        uint64_t nowUs = usecTimestamp();
        float measuredDt = (float)(nowUs - lastTime) / 1000000.0f;
        lastTime = nowUs;
        if (measuredDt < 0.001f) measuredDt = 0.005f;
        if (measuredDt > 0.050f) measuredDt = 0.050f;
        TickType_t nowTick = xTaskGetTickCount();

        portENTER_CRITICAL(&flowDiagMux);
        flowDiag.lastPollTick = (uint32_t)nowTick;
        flowDiag.motion = currentMotion.motion;
        flowDiag.squal = currentMotion.squal;
        flowDiag.shutter = currentMotion.shutter;
        flowDiag.deltaX = currentMotion.deltaX;
        flowDiag.deltaY = currentMotion.deltaY;
        portEXIT_CRITICAL(&flowDiagMux);

        // Flip motion information to comply with sensor mounting
        // (might need to be changed if mounted differently)
        int16_t accpx = -currentMotion.deltaY;
        int16_t accpy = -currentMotion.deltaX;

        // Outlier removal
        if (abs(accpx) < OULIER_LIMIT && abs(accpy) < OULIER_LIMIT) {
        if (useAdaptiveStd)
        {
        // The standard deviation is fitted by measurements flying over low and high texture 
        //   and looking at the shutter time
        float shutter_f = (float)currentMotion.shutter;
        stdFlow=0.0007984f *shutter_f + 0.4335f;


        // The formula with the amount of features instead
        /*float squal_f = (float)currentMotion.squal;
        stdFlow =  -0.01257f * squal_f + 4.406f; */
        if (stdFlow < 0.1f) stdFlow=0.1f;
        } else {
        stdFlow = flowStdFixed;
        }
            // Form flow measurement struct and push into the EKF
            flowMeasurement_t flowData;
            flowData.stdDevX = stdFlow;    // [pixels] should perhaps be made larger?
            flowData.stdDevY = stdFlow;    // [pixels] should perhaps be made larger?

// if task watchdog triggered,flow frequency should set lower
#if CONFIG_FREERTOS_UNICORE
            flowData.dt = 0.01;
#else
            flowData.dt = 0.005;
#endif

#if defined(USE_MA_SMOOTHING)
            // Use MA Smoothing
            pixelAverages.averageX[pixelAverages.ptr] = (float32_t)accpx;
            pixelAverages.averageY[pixelAverages.ptr] = (float32_t)accpy;

            float32_t meanX;
            float32_t meanY;

            xtensa_mean_f32(pixelAverages.averageX, AVERAGE_HISTORY_LENGTH, &meanX);
            xtensa_mean_f32(pixelAverages.averageY, AVERAGE_HISTORY_LENGTH, &meanY);

            pixelAverages.ptr = (pixelAverages.ptr + 1) % AVERAGE_HISTORY_LENGTH;

            flowData.dpixelx = (float)meanX;   // [pixels]
            flowData.dpixely = (float)meanY;   // [pixels]
#elif defined(USE_LP_FILTER)
            // Use LP filter measurements
            flowData.dpixelx = LP_CONSTANT * dpixelx_previous + (1.0f - LP_CONSTANT) * (float)accpx;
            flowData.dpixely = LP_CONSTANT * dpixely_previous + (1.0f - LP_CONSTANT) * (float)accpy;
            dpixelx_previous = flowData.dpixelx;
            dpixely_previous = flowData.dpixely;
#else
            // Use raw measurements
            flowData.dpixelx = (float)accpx;
            flowData.dpixely = (float)accpy;
#endif

            // Push measurements into the estimator (100 Hz continuous flow in POSHOLD_MODE).
            const bool isPosHold = (get_flight_mode() == POSHOLD_MODE);
            if (!isPosHold) {
                posholdLastEnqueuedFlowUs = 0ULL;
                posholdZeroFlowStreak = 0U;
                posholdSubpixelAccumDt = 0.0f;
            } else if (posholdRuntimeGetPhase() == POSHOLD_PHASE_GROUND) {
                posholdCalibServiceBackground();
            }
            const bool posholdMotionValid =
                (isPosHold && currentMotion.motion == 0xB0U && currentMotion.squal >= 12U);
            const bool dimActiveStickBlur =
                (isPosHold && posholdRuntimeIsXYStickActive() &&
                 currentMotion.shutter >= 7200U && currentMotion.squal < 30U);
            bool posholdZeroFlowValid = false;
            if (isPosHold && ((currentMotion.motion & 0x80U) == 0U)) {
                if (currentMotion.squal >= 14U) {
                    if (posholdZeroFlowStreak < 250U) {
                        posholdZeroFlowStreak++;
                    }
                    if (!dimActiveStickBlur &&
                        currentMotion.squal >= 18U &&
                        posholdZeroFlowStreak >= 6U &&
                        posholdEstimatorAllowSubpixelZeroFlow(posholdZeroFlowStreak)) {
                        /* Only anchor zero-flow after >=60ms without integer sub-pixel rollover
                         * (<1.9 cm/s at 0.50m) while stationary and non-rotating. */
                        posholdZeroFlowValid = true;
                    }
                } else {
                    /* Low-squal surface correlation dropout: reset sub-pixel dt & gyro window. */
                    posholdZeroFlowStreak = 0U;
                    posholdSubpixelAccumDt = 0.0f;
                    posholdEstimatorResetFlowGyroWindow();
                }
            } else if (isPosHold) {
                posholdZeroFlowStreak = 0U;
            }
            const bool legacyMotionValid =
                (!isPosHold && currentMotion.motion == 0xB0U);
            if (!useFlowDisabled &&
                (legacyMotionValid || posholdMotionValid || posholdZeroFlowValid)) {
                if (isPosHold) {
                    /* Match flowData.dt strictly to the exact sub-pixel + EKF gyro accumulation
                     * window across skipped high-squal 0x30 polls (up to 65ms), so both sub-pixel
                     * rollover velocity (px / accumDt) and window-averaged gyro (omega * accumDt)
                     * cancel with zero window mismatch. */
                    float accumDt = posholdSubpixelAccumDt + measuredDt;
                    if (accumDt < 0.005f) accumDt = 0.005f;
                    if (accumDt > 0.065f) accumDt = 0.065f;
                    posholdSubpixelAccumDt = 0.0f;
                    if (posholdZeroFlowValid) {
                        posholdZeroFlowStreak = 0U;
                    }
                    posholdLastEnqueuedFlowUs = nowUs;
                    flowData.dt = accumDt;

                    float dimFrac = 0.0f;
                    if (currentMotion.shutter > 4200U) {
                        dimFrac = (float)(currentMotion.shutter - 4200U) / 3991.0f;
                        if (dimFrac > 1.0f) dimFrac = 1.0f;
                    }
                    flowData.dpixelx = posholdZeroFlowValid ? 0.0f : (float)accpx;
                    flowData.dpixely = posholdZeroFlowValid ? 0.0f : (float)accpy;

                    const float dimPenalty = 1.15f * dimFrac;
                    float squalPenalty = 0.0f;
                    if (currentMotion.squal < 35U) {
                        squalPenalty = 0.85f * ((float)(35U - currentMotion.squal) / 23.0f);
                        if (squalPenalty > 0.85f) squalPenalty = 0.85f;
                    }
                    const float zeroPenalty = posholdZeroFlowValid
                                                  ? (1.35f * POSHOLD_FLOW_ZERO_STD_ADD)
                                                  : 0.0f;
                    /* Scale pixel stdDev with accumDt / 10ms so a multi-frame accumulated packet
                     * (where H_px grows proportional to dt) keeps bounded velocity Kalman gain. */
                    float dtScale = accumDt / 0.010f;
                    if (dtScale < 1.0f) dtScale = 1.0f;
                    if (dtScale > 6.5f) dtScale = 6.5f;
                    flowData.stdDevX = (POSHOLD_FLOW_STD_BASE_XY + dimPenalty + squalPenalty + zeroPenalty) * dtScale;
                    flowData.stdDevY = flowData.stdDevX;
                    stdFlow = flowData.stdDevX;
                } else {
                    flowData.dt = measuredDt;
                }
                if (currentMotion.motion == 0xB0U) {
                    portENTER_CRITICAL(&flowDiagMux);
                    flowDiag.lastMotionTick = (uint32_t)nowTick;
                    portEXIT_CRITICAL(&flowDiagMux);
                }
                estimatorEnqueueFlow(&flowData);
            } else if (isPosHold) {
                if (((currentMotion.motion & 0x80U) == 0U) && currentMotion.squal >= 14U) {
                    posholdSubpixelAccumDt += measuredDt;
                    if (posholdSubpixelAccumDt > 0.055f) {
                        posholdSubpixelAccumDt = 0.055f;
                    }
                } else {
                    posholdSubpixelAccumDt = 0.0f;
                    posholdEstimatorResetFlowGyroWindow();
                }
            }
        } else {
            outlierCount++;
            if (get_flight_mode() == POSHOLD_MODE) {
                posholdZeroFlowStreak = 0U;
                posholdSubpixelAccumDt = 0.0f;
                posholdEstimatorResetFlowGyroWindow();
            }
        }
    }
}

// static void flowdeck1Init()
// {
//   if (isInit1 || isInit2) {
//     return;
//   }

//   // Initialize the VL53L0 sensor using the zRanger deck driver
//   const DeckDriver *zRanger = deckFindDriverByName("bcZRanger");
//   zRanger->init(NULL);

//   if (pmw3901Init(NCS_PIN))
//   {
//     xTaskCreate(flowdeckTask, FLOW_TASK_NAME, FLOW_TASK_STACKSIZE, NULL,
//                 FLOW_TASK_PRI, NULL);

//     isInit1 = true;
//   }
// }

// static bool flowdeck1Test()
// {
//   if (!isInit1) {
//     DEBUG_PRINTD("Error while initializing the PMW3901 sensor\n");
//   }

//   // Test the VL53L0 driver
//   const DeckDriver *zRanger = deckFindDriverByName("bcZRanger");

//   return zRanger->test();
// }

void flowdeck2Init()
{
	if (isInit1 || isInit2) {
        return;
    }

    // Initialize the VL53L1 sensor using the zRanger deck driver
    // const DeckDriver *zRanger = deckFindDriverByName("bcZRanger2");
    // zRanger->init(NULL);

    for (int attempt = 0; attempt < 3; attempt++) {
        if (pmw3901Init(NCS_PIN)) {
#if !CONFIG_FREERTOS_UNICORE
            xTaskCreatePinnedToCore(flowdeckTask, FLOW_TASK_NAME, FLOW_TASK_STACKSIZE, NULL, FLOW_TASK_PRI, NULL, 1);
#else
            xTaskCreate(flowdeckTask, FLOW_TASK_NAME, FLOW_TASK_STACKSIZE, NULL, FLOW_TASK_PRI, NULL);
#endif
            isInit2 = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

bool flowdeck2Test()
{
    if (!isInit2) {
        DEBUG_PRINTD("Error while initializing the PMW3901 sensor\n");
    }

    // Test the VL53L1 driver
    //const DeckDriver *zRanger = deckFindDriverByName("bcZRanger2");

    return isInit2;//zRanger->test();
}

LOG_GROUP_START(motion)
LOG_ADD(LOG_UINT8, motion, &currentMotion.motion)
LOG_ADD(LOG_INT16, deltaX, &currentMotion.deltaX)
LOG_ADD(LOG_INT16, deltaY, &currentMotion.deltaY)
LOG_ADD(LOG_UINT16, shutter, &currentMotion.shutter)
LOG_ADD(LOG_UINT8, maxRaw, &currentMotion.maxRawData)
LOG_ADD(LOG_UINT8, minRaw, &currentMotion.minRawData)
LOG_ADD(LOG_UINT8, Rawsum, &currentMotion.rawDataSum)
LOG_ADD(LOG_UINT8, outlierCount, &outlierCount)
LOG_ADD(LOG_UINT8, squal, &currentMotion.squal)
LOG_ADD(LOG_FLOAT, std, &stdFlow)
LOG_GROUP_STOP(motion)

PARAM_GROUP_START(motion)
PARAM_ADD(PARAM_UINT8, disable, &useFlowDisabled)
PARAM_ADD(PARAM_UINT8, adaptive, &useAdaptiveStd)
PARAM_ADD(PARAM_FLOAT, flowStdFixed, &flowStdFixed)
PARAM_GROUP_STOP(motion)

PARAM_GROUP_START(deck)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, bcFlow, &isInit1)
PARAM_ADD(PARAM_UINT8 | PARAM_RONLY, bcFlow2, &isInit2)
PARAM_GROUP_STOP(deck)
