/**
 * Authored by Michael Hamer (http://www.mikehamer.info), June 2016
 * Thank you to Mark Mueller (www.mwm.im) for advice during implementation,
 * and for derivation of the original filter in the below-cited paper.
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
 * ============================================================================
 *
 * The Kalman filter implemented in this file is based on the papers:
 *
 * "Fusing ultra-wideband range measurements with accelerometers and rate gyroscopes for quadrocopter state estimation"
 * http://ieeexplore.ieee.org/xpl/articleDetails.jsp?arnumber=7139421
 *
 * and
 *
 * "Covariance Correction Step for Kalman Filtering with an Attitude"
 * http://arc.aiaa.org/doi/abs/10.2514/1.G000848
 *
 * Academic citation would be appreciated.
 *
 * BIBTEX ENTRIES:
      @INPROCEEDINGS{MuellerHamerUWB2015,
      author  = {Mueller, Mark W and Hamer, Michael and D’Andrea, Raffaello},
      title   = {Fusing ultra-wideband range measurements with accelerometers and rate gyroscopes for quadrocopter state estimation},
      booktitle = {2015 IEEE International Conference on Robotics and Automation (ICRA)},
      year    = {2015},
      month   = {May},
      pages   = {1730-1736},
      doi     = {10.1109/ICRA.2015.7139421},
      ISSN    = {1050-4729}}

      @ARTICLE{MuellerCovariance2016,
      author={Mueller, Mark W and Hehn, Markus and D’Andrea, Raffaello},
      title={Covariance Correction Step for Kalman Filtering with an Attitude},
      journal={Journal of Guidance, Control, and Dynamics},
      pages={1--7},
      year={2016},
      publisher={American Institute of Aeronautics and Astronautics}}
 *
 * ============================================================================
 *
 * MAJOR CHANGELOG:
 * 2016.06.28, Mike Hamer: Initial version
 * 2019.04.12, Kristoffer Richardsson: Refactored, separated kalman implementation from OS related functionality
 *
 */
#include <inttypes.h>
#include "kalman_core.h"
#include "estimator_kalman.h"
#include "kalman_supervisor.h"


#include "stm32_legacy.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "semphr.h"
#include "sensors.h"
#include "static_mem.h"

#include "system.h"
#include "log.h"
#include "param.h"
#include "physicalConstants.h"

#include "statsCnt.h"
#include "rateSupervisor.h"
#include "config.h"
#include "crtp_commander.h"
#include "poshold_state.h"
#include "flowdeck_v1v2.h"
#include "num.h"

#define DEBUG_MODULE "ESTKALMAN"
#include "debug_cf.h"


// #define KALMAN_USE_BARO_UPDATE


/**
 * Additionally, the filter supports the incorporation of additional sensors into the state estimate
 *
 * This is done via the external functions:
 * - bool estimatorKalmanEnqueueUWBPacket(uwbPacket_t *uwb)
 * - bool estimatorKalmanEnqueuePosition(positionMeasurement_t *pos)
 * - bool estimatorKalmanEnqueueDistance(distanceMeasurement_t *dist)
 *
 * As well as by the following internal functions and datatypes
 */

// Distance-to-point measurements
static xQueueHandle distDataQueue;
STATIC_MEM_QUEUE_ALLOC(distDataQueue, 10, sizeof(distanceMeasurement_t));

static inline bool stateEstimatorHasDistanceMeasurement(distanceMeasurement_t *dist) {
  return (pdTRUE == xQueueReceive(distDataQueue, dist, 0));
}

// Direct measurements of Crazyflie position
static xQueueHandle posDataQueue;
STATIC_MEM_QUEUE_ALLOC(posDataQueue, 10, sizeof(positionMeasurement_t));

static inline bool stateEstimatorHasPositionMeasurement(positionMeasurement_t *pos) {
  return (pdTRUE == xQueueReceive(posDataQueue, pos, 0));
}

// Direct measurements of Crazyflie pose
static xQueueHandle poseDataQueue;
STATIC_MEM_QUEUE_ALLOC(poseDataQueue, 10, sizeof(poseMeasurement_t));

static inline bool stateEstimatorHasPoseMeasurement(poseMeasurement_t *pose) {
  return (pdTRUE == xQueueReceive(poseDataQueue, pose, 0));
}

// Measurements of a UWB Tx/Rx
static xQueueHandle tdoaDataQueue;
STATIC_MEM_QUEUE_ALLOC(tdoaDataQueue, 10, sizeof(tdoaMeasurement_t));

static inline bool stateEstimatorHasTDOAPacket(tdoaMeasurement_t *uwb) {
  return (pdTRUE == xQueueReceive(tdoaDataQueue, uwb, 0));
}

// Measurements of flow (dnx, dny)
static xQueueHandle flowDataQueue;
STATIC_MEM_QUEUE_ALLOC(flowDataQueue, 10, sizeof(flowMeasurement_t));

static inline bool stateEstimatorHasFlowPacket(flowMeasurement_t *flow) {
  return (pdTRUE == xQueueReceive(flowDataQueue, flow, 0));
}

// Measurements of TOF from laser sensor
static xQueueHandle tofDataQueue;
STATIC_MEM_QUEUE_ALLOC(tofDataQueue, 10, sizeof(tofMeasurement_t));

static inline bool stateEstimatorHasTOFPacket(tofMeasurement_t *tof) {
  return (pdTRUE == xQueueReceive(tofDataQueue, tof, 0));
}

// Absolute height measurement along the room Z
static xQueueHandle heightDataQueue;
STATIC_MEM_QUEUE_ALLOC(heightDataQueue, 10, sizeof(heightMeasurement_t));

static inline bool stateEstimatorHasHeightPacket(heightMeasurement_t *height) {
  return (pdTRUE == xQueueReceive(heightDataQueue, height, 0));
}


static xQueueHandle yawErrorDataQueue;
STATIC_MEM_QUEUE_ALLOC(yawErrorDataQueue, 10, sizeof(yawErrorMeasurement_t));

static inline bool stateEstimatorHasYawErrorPacket(yawErrorMeasurement_t *error)
{
  return (pdTRUE == xQueueReceive(yawErrorDataQueue, error, 0));
}

// static xQueueHandle sweepAnglesDataQueue;
// STATIC_MEM_QUEUE_ALLOC(sweepAnglesDataQueue, 10, sizeof(sweepAngleMeasurement_t));

// static inline bool stateEstimatorHasSweepAnglesPacket(sweepAngleMeasurement_t *angles)
// {
//   return (pdTRUE == xQueueReceive(sweepAnglesDataQueue, angles, 0));
// }

// Semaphore to signal that we got data from the stabilzer loop to process
static SemaphoreHandle_t runTaskSemaphore;

// Mutex to protect data that is shared between the task and
// functions called by the stabilizer loop
static SemaphoreHandle_t dataMutex;
static StaticSemaphore_t dataMutexBuffer;


/**
 * Constants used in the estimator
 */

//thrust is thrust mapped for 65536 <==> 60 GRAMS!
#define CONTROL_TO_ACC (GRAVITY_MAGNITUDE*60.0f/(CF_MASS*1000.0f)/65536.0f)


/**
 * Tuning parameters
 */
#define PREDICT_RATE RATE_100_HZ // this is slower than the IMU update rate of 500Hz
#define PREDICTION_INTERVAL_TICKS S2T(1.0f / PREDICT_RATE)
#define BARO_RATE RATE_25_HZ

// the point at which the dynamics change from stationary to flying
#define IN_FLIGHT_THRUST_THRESHOLD (GRAVITY_MAGNITUDE*0.1f)
#define IN_FLIGHT_TIME_THRESHOLD (500)

// The bounds on the covariance, these shouldn't be hit, but sometimes are... why?
#define MAX_COVARIANCE (100)
#define MIN_COVARIANCE (1e-6f)



/**
 * Quadrocopter State
 *
 * The internally-estimated state is:
 * - X, Y, Z: the quad's position in the global frame
 * - PX, PY, PZ: the quad's velocity in its body frame
 * - D0, D1, D2: attitude error
 *
 * For more information, refer to the paper
 */

NO_DMA_CCM_SAFE_ZERO_INIT static kalmanCoreData_t coreData;

/**
 * Internal variables. Note that static declaration results in default initialization (to 0)
 */

static bool isInit = false;

static Axis3f accAccumulator;
static float thrustAccumulator;
static Axis3f gyroAccumulator;
static float baroAslAccumulator;
static uint32_t accAccumulatorCount;
static uint32_t thrustAccumulatorCount;
static uint32_t gyroAccumulatorCount;
static uint32_t baroAccumulatorCount;
static bool quadIsFlying = false;
static uint32_t lastFlightCmd;
static uint32_t takeoffTime;
static volatile uint32_t lastTofUpdateTick = 0;
static volatile uint32_t lastFlowUpdateTick = 0;
static volatile bool resetXYRequested = false;

// Data used to enable the task and stabilizer loop to run with minimal locking
static state_t taskEstimatorState; // The estimator state produced by the task, copied to the stabilzer when needed.
static Axis3f gyroSnapshot; // A snpashot of the latest gyro data, used by the task
static Axis3f accSnapshot; // A snpashot of the latest acc data, used by the task
static Axis3f posholdGyroBiasDegS;
static Axis3f posholdFlowWinGyroSum;
static uint32_t posholdFlowWinGyroCount = 0U;
static Axis3f posholdPrevFlowWinGyroDegS;
static bool posholdPrevFlowWinValid = false;
static float posholdFiltFlowRateX = 0.0f;
static float posholdFiltFlowRateY = 0.0f;
static Axis3f posholdFiltFlowGyroDegS;
static bool posholdFlowRateFilterValid = false;
static int8_t posholdFlowOutlierStreakX = 0;
static int8_t posholdFlowOutlierStreakY = 0;
static float posholdPredQ[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static bool posholdPredQuatValid = false;
static Axis3f posholdGndAccFilt = {.x = 0.0f, .y = 0.0f, .z = GRAVITY_MAGNITUDE};
static bool posholdGndAccValid = false;
static float posholdHoverAccBiasX = 0.0f;
static float posholdHoverAccBiasY = 0.0f;
static bool posholdFlowUpdatedThisStep = false;
static float posholdLastFlowStdPx = 2.0f;
static bool posholdFlatOnGround = true;

#define POSHOLD_GYRO_BIAS_MAX_DPS     3.5f
#define POSHOLD_GYRO_GND_QUIET_DPS    3.5f
#define POSHOLD_GYRO_GND_TAU_S        0.50f
#define POSHOLD_GYRO_BIAS_KB          0.15f
#define POSHOLD_FLOW_OMEGA_FACTOR     1.20f
#define POSHOLD_FLOW_MATCHED_TAU_S    0.0110f
#define POSHOLD_HOVER_ACC_BIAS_MAX    0.70f
/* Wide sanity guard only (never clips asymmetric vibration waveforms <= 0.01 rad,
 * preserving 100% linear zero-sum cancellation against AC vibration rectification). */
#define POSHOLD_GYRO_ATT_ERR_CLAMP    0.05f

// Statistics
#define ONE_SECOND 1000
static STATS_CNT_RATE_DEFINE(updateCounter, ONE_SECOND);
static STATS_CNT_RATE_DEFINE(predictionCounter, ONE_SECOND);
static STATS_CNT_RATE_DEFINE(baroUpdateCounter, ONE_SECOND);
static STATS_CNT_RATE_DEFINE(finalizeCounter, ONE_SECOND);
static STATS_CNT_RATE_DEFINE(measurementAppendedCounter, ONE_SECOND);
static STATS_CNT_RATE_DEFINE(measurementNotAppendedCounter, ONE_SECOND);

static rateSupervisor_t rateSupervisorContext;

#define WARNING_HOLD_BACK_TIME M2T(2000)
static uint32_t warningBlockTime = 0;

#ifdef KALMAN_USE_BARO_UPDATE
static const bool useBaroUpdate = true;
#else
static const bool useBaroUpdate = false;
#endif

static void kalmanTask(void* parameters);
static bool predictStateForward(uint32_t osTick, float dt);
static bool updateQueuedMeasurments(const Axis3f *gyro, const uint32_t tick);

STATIC_MEM_TASK_ALLOC_STACK_NO_DMA_CCM_SAFE(kalmanTask, KALMAN_TASK_STACKSIZE);

// --------------------------------------------------

// Called one time during system startup
void estimatorKalmanTaskInit() {
  distDataQueue = STATIC_MEM_QUEUE_CREATE(distDataQueue);
  posDataQueue = STATIC_MEM_QUEUE_CREATE(posDataQueue);
  poseDataQueue = STATIC_MEM_QUEUE_CREATE(poseDataQueue);
  tdoaDataQueue = STATIC_MEM_QUEUE_CREATE(tdoaDataQueue);
  flowDataQueue = STATIC_MEM_QUEUE_CREATE(flowDataQueue);
  tofDataQueue = STATIC_MEM_QUEUE_CREATE(tofDataQueue);
  heightDataQueue = STATIC_MEM_QUEUE_CREATE(heightDataQueue);
  yawErrorDataQueue = STATIC_MEM_QUEUE_CREATE(yawErrorDataQueue);
  //sweepAnglesDataQueue = STATIC_MEM_QUEUE_CREATE(sweepAnglesDataQueue);

  vSemaphoreCreateBinary(runTaskSemaphore);

  dataMutex = xSemaphoreCreateMutexStatic(&dataMutexBuffer);

  STATIC_MEM_TASK_CREATE_PINNED(kalmanTask, kalmanTask, KALMAN_TASK_NAME, NULL, KALMAN_TASK_PRI, 1);

  isInit = true;
}

bool estimatorKalmanTaskTest() {
  return isInit;
}

static void kalmanTask(void* parameters) {
  systemWaitStart();

  uint32_t lastPrediction = xTaskGetTickCount();
  uint32_t nextPrediction = lastPrediction + PREDICTION_INTERVAL_TICKS;
  uint32_t lastPNUpdate = xTaskGetTickCount();
  uint32_t nextBaroUpdate = xTaskGetTickCount();

  rateSupervisorInit(&rateSupervisorContext, T2M(xTaskGetTickCount()), 1000, 95, 105, 1);

  while (true) {
    xSemaphoreTake(runTaskSemaphore, portMAX_DELAY);

    // If the client triggers an estimator reset via parameter update
    if (coreData.resetEstimation) {
      estimatorKalmanInit();
      paramSetInt(paramGetVarId("kalman", "resetEstimation"), 0);
    }

    // Tracks whether an update to the state has been made, and the state therefore requires finalization
    bool doneUpdate = false;

    uint32_t osTick = xTaskGetTickCount(); // would be nice if this had a precision higher than 1ms...

  #ifdef KALMAN_DECOUPLE_XY
    kalmanCoreDecoupleXY(&coreData);
  #endif

    // Run the system dynamics to predict the state forward.
    if ((int32_t)(osTick - nextPrediction) >= 0) { // update at the PREDICT_RATE
      float dt = T2S(osTick - lastPrediction);
      if (predictStateForward(osTick, dt)) {
        lastPrediction = osTick;
        doneUpdate = true;
        STATS_CNT_RATE_EVENT(&predictionCounter);
      }

      // Advance from the previous deadline instead of from the actual wake-up
      // time. This prevents scheduler jitter from accumulating and reducing
      // the long-term prediction rate. Skip deadlines already in the past;
      // the prediction above used the complete elapsed dt.
      do {
        nextPrediction += PREDICTION_INTERVAL_TICKS;
      } while ((int32_t)(osTick - nextPrediction) >= 0);

      if (!rateSupervisorValidate(&rateSupervisorContext, T2M(osTick))) {
        DEBUG_PRINTI("WARNING: Kalman prediction rate low (%"PRIu32")\n", rateSupervisorLatestCount(&rateSupervisorContext));
      }
    }

    /**
     * Add process noise (at 100 Hz PREDICT_RATE in POSHOLD_MODE so kalman_core's
     * dt^2 variance terms are not starved 10x by 1000 Hz 1ms wakeups).
     */
    {
      const bool pnReady =
          (get_flight_mode() != POSHOLD_MODE) ||
          ((int32_t)(osTick - lastPNUpdate) >= (int32_t)PREDICTION_INTERVAL_TICKS);
      if (pnReady) {
        float dt = T2S(osTick - lastPNUpdate);
        if (dt > 0.0f) {
          kalmanCoreAddProcessNoise(&coreData, dt);
          lastPNUpdate = osTick;
        }
      }
    }

    /**
     * Update the state estimate with the barometer measurements
     */
    // Accumulate the barometer measurements
    if (useBaroUpdate) {
      if (osTick > nextBaroUpdate // update at BARO_RATE
          && baroAccumulatorCount > 0)
      {
        xSemaphoreTake(dataMutex, portMAX_DELAY);
        float baroAslAverage = baroAslAccumulator / baroAccumulatorCount;
        baroAslAccumulator = 0;
        baroAccumulatorCount = 0;
        xSemaphoreGive(dataMutex);

        kalmanCoreUpdateWithBaro(&coreData, baroAslAverage, quadIsFlying);

        nextBaroUpdate = osTick + S2T(1.0f / BARO_RATE);
        doneUpdate = true;

        STATS_CNT_RATE_EVENT(&baroUpdateCounter);
      }
    }

    {
      Axis3f gyro;
      xSemaphoreTake(dataMutex, portMAX_DELAY);
      memcpy(&gyro, &gyroSnapshot, sizeof(gyro));
      xSemaphoreGive(dataMutex);

      posholdFlowUpdatedThisStep = false;
      if(updateQueuedMeasurments(&gyro, osTick)) {
        doneUpdate = true;
      }
    }

    /**
     * If an update has been made, the state is finalized:
     * - the attitude error is moved into the body attitude quaternion,
     * - the body attitude is converted into a rotation matrix for the next prediction, and
     * - correctness of the covariance matrix is ensured
     */

    if (doneUpdate)
    {
      if (get_flight_mode() == POSHOLD_MODE && quadIsFlying &&
          posholdFlowUpdatedThisStep && posholdRuntimeIsXYLockedHover() &&
          coreData.S[KC_STATE_Z] > 0.20f && coreData.R[2][2] > 0.85f) {
        /* Indirect EKF gyro-bias observer: cancels residual thermal gyro drift in
         * flight using optical-flow attitude innovations (D0, D1) before finalize
         * folds them into q and resets them to zero. */
        const float v0 = constrain(coreData.S[KC_STATE_D0],
                                   -POSHOLD_GYRO_ATT_ERR_CLAMP,
                                   POSHOLD_GYRO_ATT_ERR_CLAMP);
        const float v1 = constrain(coreData.S[KC_STATE_D1],
                                   -POSHOLD_GYRO_ATT_ERR_CLAMP,
                                   POSHOLD_GYRO_ATT_ERR_CLAMP);
        const float flowQualityWeight =
            (posholdLastFlowStdPx > 3.0f)
                ? constrain(3.0f / posholdLastFlowStdPx, 0.35f, 1.0f)
                : 1.0f;
        const float kbEff = POSHOLD_GYRO_BIAS_KB * flowQualityWeight;
        posholdGyroBiasDegS.x = constrain(
            posholdGyroBiasDegS.x - (kbEff * v0 * RAD_TO_DEG),
            -POSHOLD_GYRO_BIAS_MAX_DPS, POSHOLD_GYRO_BIAS_MAX_DPS);
        posholdGyroBiasDegS.y = constrain(
            posholdGyroBiasDegS.y - (kbEff * v1 * RAD_TO_DEG),
            -POSHOLD_GYRO_BIAS_MAX_DPS, POSHOLD_GYRO_BIAS_MAX_DPS);
      }
      kalmanCoreFinalize(&coreData, osTick);
      STATS_CNT_RATE_EVENT(&finalizeCounter);
      if (! kalmanSupervisorIsStateWithinBounds(&coreData)) {
        coreData.resetEstimation = true;

        if (osTick > warningBlockTime) {
          warningBlockTime = osTick + WARNING_HOLD_BACK_TIME;
          DEBUG_PRINTI("State out of bounds, resetting\n");
        }
      }
    }

    /**
     * Finally, the internal state is externalized.
     * This is done every round, since the external state includes some sensor data
     */
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    kalmanCoreExternalizeState(&coreData, &taskEstimatorState, &accSnapshot, osTick);
    xSemaphoreGive(dataMutex);

    STATS_CNT_RATE_EVENT(&updateCounter);
  }
}

void estimatorKalman(state_t *state, sensorData_t *sensors, control_t *control, const uint32_t tick)
{
  // This function is called from the stabilizer loop. It is important that this call returns
  // as quickly as possible. The dataMutex must only be locked short periods by the task.
  xSemaphoreTake(dataMutex, portMAX_DELAY);

  // Average the last IMU measurements. We do this because the prediction loop is
  // slower than the IMU loop, but the IMU information is required externally at
  // a higher rate (for body rate control).
  if (sensorsReadAcc(&sensors->acc)) {
    accAccumulator.x += sensors->acc.x;
    accAccumulator.y += sensors->acc.y;
    accAccumulator.z += sensors->acc.z;
    accAccumulatorCount++;
  }

  if (sensorsReadGyro(&sensors->gyro)) {
    gyroAccumulator.x += sensors->gyro.x;
    gyroAccumulator.y += sensors->gyro.y;
    gyroAccumulator.z += sensors->gyro.z;
    gyroAccumulatorCount++;
    if (get_flight_mode() == POSHOLD_MODE) {
      posholdFlowWinGyroSum.x += sensors->gyro.x;
      posholdFlowWinGyroSum.y += sensors->gyro.y;
      posholdFlowWinGyroSum.z += sensors->gyro.z;
      posholdFlowWinGyroCount++;
    }
  }

  // Average the thrust command from the last time steps, generated externally by the controller
  thrustAccumulator += control->thrust;
  thrustAccumulatorCount++;

  // Average barometer data
  if (useBaroUpdate) {
    if (sensorsReadBaro(&sensors->baro)) {
      baroAslAccumulator += sensors->baro.asl;
      baroAccumulatorCount++;
    }
  }

  // Make a copy of sensor data to be used by the task
  memcpy(&gyroSnapshot, &sensors->gyro, sizeof(gyroSnapshot));
  memcpy(&accSnapshot, &sensors->acc, sizeof(accSnapshot));

  // Copy the latest state, calculated by the task
  memcpy(state, &taskEstimatorState, sizeof(state_t));

  /* Synchronous 1000 Hz SO(3) quaternion OutputPredictor for POSHOLD_MODE:
   * bridges the asynchronous 100 Hz kalmanTask quaternion updates with continuous
   * bias-corrected 1000 Hz gyro propagation + 18 ms smooth innovation relaxation,
   * eliminating 10 ms Zero-Order-Hold phase lag and 100->500 Hz staircase D-kicks. */
  if (get_flight_mode() == POSHOLD_MODE) {
    const float eq0 = state->attitudeQuaternion.w;
    const float eq1 = state->attitudeQuaternion.x;
    const float eq2 = state->attitudeQuaternion.y;
    const float eq3 = state->attitudeQuaternion.z;
    const float eqNorm2 = eq0 * eq0 + eq1 * eq1 + eq2 * eq2 + eq3 * eq3;
    if (eqNorm2 > 0.5f && isfinite(sensors->gyro.x) &&
        isfinite(sensors->gyro.y) && isfinite(sensors->gyro.z)) {
      if (!posholdPredQuatValid || resetXYRequested) {
        posholdPredQ[0] = eq0;
        posholdPredQ[1] = eq1;
        posholdPredQ[2] = eq2;
        posholdPredQ[3] = eq3;
        posholdPredQuatValid = true;
      } else {
        const float dtImu = 1.0f / (float)RATE_MAIN_LOOP;
        const float hx = 0.5f * (sensors->gyro.x - posholdGyroBiasDegS.x) * DEG_TO_RAD * dtImu;
        const float hy = 0.5f * (sensors->gyro.y - posholdGyroBiasDegS.y) * DEG_TO_RAD * dtImu;
        const float hz = 0.5f * (sensors->gyro.z - posholdGyroBiasDegS.z) * DEG_TO_RAD * dtImu;
        const float pq0 = posholdPredQ[0];
        const float pq1 = posholdPredQ[1];
        const float pq2 = posholdPredQ[2];
        const float pq3 = posholdPredQ[3];
        /* Exact body-rate right-multiplication q_pred = q_old * [1, hx, hy, hz] */
        float nq0 = pq0 - hx * pq1 - hy * pq2 - hz * pq3;
        float nq1 = hx * pq0 + pq1 + hz * pq2 - hy * pq3;
        float nq2 = hy * pq0 - hz * pq1 + pq2 + hx * pq3;
        float nq3 = hz * pq0 + hy * pq1 - hx * pq2 + pq3;

        float tq0 = eq0, tq1 = eq1, tq2 = eq2, tq3 = eq3;
        float dot = nq0 * tq0 + nq1 * tq1 + nq2 * tq2 + nq3 * tq3;
        if (dot < 0.0f) {
          tq0 = -tq0; tq1 = -tq1; tq2 = -tq2; tq3 = -tq3;
          dot = -dot;
        }
        if (dot < 0.90f) {
          nq0 = tq0; nq1 = tq1; nq2 = tq2; nq3 = tq3;
        } else {
          const float fuseAlpha = dtImu / (0.018f + dtImu);
          nq0 += fuseAlpha * (tq0 - nq0);
          nq1 += fuseAlpha * (tq1 - nq1);
          nq2 += fuseAlpha * (tq2 - nq2);
          nq3 += fuseAlpha * (tq3 - nq3);
        }
        const float invNorm = 1.0f / fmaxf(sqrtf(nq0 * nq0 + nq1 * nq1 + nq2 * nq2 + nq3 * nq3), 1e-6f);
        nq0 *= invNorm; nq1 *= invNorm; nq2 *= invNorm; nq3 *= invNorm;
        posholdPredQ[0] = nq0;
        posholdPredQ[1] = nq1;
        posholdPredQ[2] = nq2;
        posholdPredQ[3] = nq3;

        const float yawRad = atan2f(2.0f * (nq1 * nq2 + nq0 * nq3),
                                    nq0 * nq0 + nq1 * nq1 - nq2 * nq2 - nq3 * nq3);
        const float pitchSin = constrain(-2.0f * (nq1 * nq3 - nq0 * nq2), -1.0f, 1.0f);
        const float pitchRad = asinf(pitchSin);
        const float rollRad = atan2f(2.0f * (nq2 * nq3 + nq0 * nq1),
                                     nq0 * nq0 - nq1 * nq1 - nq2 * nq2 + nq3 * nq3);
        state->attitude.roll = rollRad * RAD_TO_DEG;
        state->attitude.pitch = -pitchRad * RAD_TO_DEG;
        state->attitude.yaw = yawRad * RAD_TO_DEG;
        state->attitudeQuaternion.w = nq0;
        state->attitudeQuaternion.x = nq1;
        state->attitudeQuaternion.y = nq2;
        state->attitudeQuaternion.z = nq3;
      }
    }
  } else {
    posholdPredQuatValid = false;
  }
  xSemaphoreGive(dataMutex);

  xSemaphoreGive(runTaskSemaphore);
}

static void posholdResetHorizontalStateAndCov(kalmanCoreData_t *core, bool resetVerticalGround)
{
  const kalmanCoreStateIdx_t horizStates[6] = {
    KC_STATE_X, KC_STATE_Y, KC_STATE_PX, KC_STATE_PY, KC_STATE_D0, KC_STATE_D1
  };
  for (int idx = 0; idx < 6; idx++) {
    const int s = (int)horizStates[idx];
    core->S[s] = 0.0f;
    for (int k = 0; k < KC_STATE_DIM; k++) {
      core->P[s][k] = 0.0f;
      core->P[k][s] = 0.0f;
    }
    /* Allow 0.04 rad (~2.3 deg) initial roll/pitch attitude uncertainty so EKF
     * optical flow immediately corrects any cold-boot IMU-to-thrust tilt within 0.25s,
     * while keeping X/Y/PX/PY tightly zeroed on the floor. */
    core->P[s][s] = (s == KC_STATE_D0 || s == KC_STATE_D1) ? 1.6e-3f : 1e-4f;
  }
  if (resetVerticalGround) {
    core->S[KC_STATE_Z] = 0.0f;
    core->S[KC_STATE_PZ] = 0.0f;
    for (int k = 0; k < KC_STATE_DIM; k++) {
      core->P[KC_STATE_Z][k] = 0.0f;
      core->P[k][KC_STATE_Z] = 0.0f;
      core->P[KC_STATE_PZ][k] = 0.0f;
      core->P[k][KC_STATE_PZ] = 0.0f;
    }
    core->P[KC_STATE_Z][KC_STATE_Z] = 1e-4f;
    core->P[KC_STATE_PZ][KC_STATE_PZ] = 1e-4f;
  }
}

bool posholdEstimatorIsStationaryForZeroFlow(void)
{
  return posholdEstimatorAllowSubpixelZeroFlow(6U);
}

bool posholdEstimatorAllowSubpixelZeroFlow(uint8_t zeroStreak)
{
  if (get_flight_mode() != POSHOLD_MODE || zeroStreak < 6U || posholdRuntimeIsXYStickActive()) {
    return false;
  }
  const float gx = fabsf(gyroSnapshot.x - posholdGyroBiasDegS.x);
  const float gy = fabsf(gyroSnapshot.y - posholdGyroBiasDegS.y);
  const float vx = fabsf(coreData.S[KC_STATE_PX]);
  const float vy = fabsf(coreData.S[KC_STATE_PY]);
  /* Only synthesize 0-pixel anchoring after >=60ms without 1-count sub-pixel rollover
   * (<1.9 cm/s at 0.50m) while truly stationary and non-rotating: prevents premature
   * fake zero-flow braking from erasing 2..15 cm/s hover drift on 0x30 polls. */
  if (vx < 0.040f && vy < 0.040f && gx < 4.5f && gy < 4.5f) {
    return true;
  }
  return false;
}

void posholdEstimatorResetFlowGyroWindow(void)
{
  if (!isInit) {
    return;
  }
  xSemaphoreTake(dataMutex, portMAX_DELAY);
  posholdFlowWinGyroSum = (Axis3f){.axis = {0}};
  posholdFlowWinGyroCount = 0U;
  xSemaphoreGive(dataMutex);
  posholdPrevFlowWinValid = false;
}

void posholdEstimatorGetHoverAccBias(float *bx, float *by)
{
  if (bx) *bx = posholdHoverAccBiasX;
  if (by) *by = posholdHoverAccBiasY;
}

void posholdEstimatorSetHoverAccBias(float bx, float by)
{
  if (isfinite(bx) && isfinite(by)) {
    posholdHoverAccBiasX = constrain(bx, -POSHOLD_HOVER_ACC_BIAS_MAX, POSHOLD_HOVER_ACC_BIAS_MAX);
    posholdHoverAccBiasY = constrain(by, -POSHOLD_HOVER_ACC_BIAS_MAX, POSHOLD_HOVER_ACC_BIAS_MAX);
  }
}

static bool predictStateForward(uint32_t osTick, float dt) {
  if (gyroAccumulatorCount == 0
      || accAccumulatorCount == 0
      || thrustAccumulatorCount == 0)
  {
    return false;
  }

  xSemaphoreTake(dataMutex, portMAX_DELAY);

  // gyro is in deg/sec but the estimator requires rad/sec
  Axis3f gyroAverage;
  gyroAverage.x = gyroAccumulator.x * DEG_TO_RAD / gyroAccumulatorCount;
  gyroAverage.y = gyroAccumulator.y * DEG_TO_RAD / gyroAccumulatorCount;
  gyroAverage.z = gyroAccumulator.z * DEG_TO_RAD / gyroAccumulatorCount;

  // accelerometer is in Gs but the estimator requires ms^-2
  Axis3f accAverage;
  accAverage.x = accAccumulator.x * GRAVITY_MAGNITUDE / accAccumulatorCount;
  accAverage.y = accAccumulator.y * GRAVITY_MAGNITUDE / accAccumulatorCount;
  accAverage.z = accAccumulator.z * GRAVITY_MAGNITUDE / accAccumulatorCount;

  // thrust is in grams, we need ms^-2
  float thrustAverage = thrustAccumulator * CONTROL_TO_ACC / thrustAccumulatorCount;

  accAccumulator = (Axis3f){.axis={0}};
  accAccumulatorCount = 0;
  gyroAccumulator = (Axis3f){.axis={0}};
  gyroAccumulatorCount = 0;
  thrustAccumulator = 0;
  thrustAccumulatorCount = 0;

  xSemaphoreGive(dataMutex);

  // TODO: Find a better check for whether the quad is flying
  // Assume that the flight begins when the thrust is large enough and for now we never stop "flying".
  if (thrustAverage > IN_FLIGHT_THRUST_THRESHOLD) {
    lastFlightCmd = osTick;
    if (!quadIsFlying) {
      takeoffTime = lastFlightCmd;
    }
  }
  quadIsFlying = (osTick-lastFlightCmd) < IN_FLIGHT_TIME_THRESHOLD;

  if (get_flight_mode() == POSHOLD_MODE) {
    const poshold_phase_t phPhase = posholdRuntimeGetPhase();
    const float rawDegX = gyroAverage.x * RAD_TO_DEG;
    const float rawDegY = gyroAverage.y * RAD_TO_DEG;
    const float rawDegZ = gyroAverage.z * RAD_TO_DEG;
    if (!quadIsFlying && phPhase == POSHOLD_PHASE_GROUND) {
      /* True when resting on a normal flat/gently sloped floor (<~10 deg raw gravity tilt),
       * false when tipped on an obstacle (>12 deg pre-takeoff interlock still trips). */
      posholdFlatOnGround =
          (fabsf(accAverage.x) < 1.80f && fabsf(accAverage.y) < 1.80f &&
           accAverage.z > 8.5f);
      if (fabsf(rawDegX) < POSHOLD_GYRO_GND_QUIET_DPS &&
          fabsf(rawDegY) < POSHOLD_GYRO_GND_QUIET_DPS &&
          fabsf(rawDegZ) < POSHOLD_GYRO_GND_QUIET_DPS) {
        /* Continuously zero thermal gyro bias drift accumulated on the warm PCB
         * between cold boot and takeoff while stationary on the ground. */
        const float alpha = constrain(dt / POSHOLD_GYRO_GND_TAU_S, 0.0f, 0.25f);
        posholdGyroBiasDegS.x = constrain(
            posholdGyroBiasDegS.x + alpha * (rawDegX - posholdGyroBiasDegS.x),
            -POSHOLD_GYRO_BIAS_MAX_DPS, POSHOLD_GYRO_BIAS_MAX_DPS);
        posholdGyroBiasDegS.y = constrain(
            posholdGyroBiasDegS.y + alpha * (rawDegY - posholdGyroBiasDegS.y),
            -POSHOLD_GYRO_BIAS_MAX_DPS, POSHOLD_GYRO_BIAS_MAX_DPS);
        posholdGyroBiasDegS.z = constrain(
            posholdGyroBiasDegS.z + alpha * (rawDegZ - posholdGyroBiasDegS.z),
            -POSHOLD_GYRO_BIAS_MAX_DPS, POSHOLD_GYRO_BIAS_MAX_DPS);
        if (posholdFlatOnGround) {
          if (!posholdGndAccValid) {
            posholdGndAccFilt = accAverage;
            posholdGndAccValid = true;
          } else {
            const float accAlpha = constrain(dt / 0.12f, 0.0f, 0.30f);
            posholdGndAccFilt.x += accAlpha * (accAverage.x - posholdGndAccFilt.x);
            posholdGndAccFilt.y += accAlpha * (accAverage.y - posholdGndAccFilt.y);
            posholdGndAccFilt.z += accAlpha * (accAverage.z - posholdGndAccFilt.z);
          }
        }
      }
    }
    gyroAverage.x -= posholdGyroBiasDegS.x * DEG_TO_RAD;
    gyroAverage.y -= posholdGyroBiasDegS.y * DEG_TO_RAD;
    gyroAverage.z -= posholdGyroBiasDegS.z * DEG_TO_RAD;

    /* In calm steady hover, F_thrust/m == -g_world, so filtered body accelerometer
     * (accAverage.x, accAverage.y) directly measures the IMU-to-thrust-plane mounting
     * offset. Subtracting this offset on the ground aligns pre-takeoff EKF attitude
     * directly to the true aerodynamic thrust vertical on any floor slope or skid tilt. */
    if (quadIsFlying && phPhase == POSHOLD_PHASE_HOVER &&
        posholdPdcaIsLearningEnabled() &&
        posholdRuntimeIsXYLockedHover() &&
        lastFlowUpdateTick != 0U &&
        ((uint32_t)(osTick - lastFlowUpdateTick) <= (uint32_t)M2T(35)) &&
        coreData.S[KC_STATE_Z] > 0.25f && coreData.R[2][2] > 0.95f &&
        fabsf(coreData.S[KC_STATE_PX]) < 0.05f &&
        fabsf(coreData.S[KC_STATE_PY]) < 0.05f &&
        fabsf(coreData.S[KC_STATE_PZ]) < 0.06f &&
        fabsf(gyroAverage.x * RAD_TO_DEG) < 5.0f &&
        fabsf(gyroAverage.y * RAD_TO_DEG) < 5.0f &&
        fabsf(coreData.R[2][0]) < 0.035f &&
        fabsf(coreData.R[2][1]) < 0.035f) {
      const float biasAlpha = constrain(dt / 2.2f, 0.0f, 0.05f);
      const float instBx = accAverage.x - GRAVITY_MAGNITUDE * coreData.R[2][0];
      const float instBy = accAverage.y - GRAVITY_MAGNITUDE * coreData.R[2][1];
      const float stepBx = constrain(instBx - posholdHoverAccBiasX, -0.25f, 0.25f);
      const float stepBy = constrain(instBy - posholdHoverAccBiasY, -0.25f, 0.25f);
      posholdHoverAccBiasX = constrain(
          posholdHoverAccBiasX + biasAlpha * stepBx,
          -POSHOLD_HOVER_ACC_BIAS_MAX, POSHOLD_HOVER_ACC_BIAS_MAX);
      posholdHoverAccBiasY = constrain(
          posholdHoverAccBiasY + biasAlpha * stepBy,
          -POSHOLD_HOVER_ACC_BIAS_MAX, POSHOLD_HOVER_ACC_BIAS_MAX);
    }
  } else {
    posholdFlowRateFilterValid = false;
    posholdGndAccValid = false;
    posholdFlatOnGround = true;
  }

  if (resetXYRequested) {
    resetXYRequested = false;
    if (get_flight_mode() == POSHOLD_MODE) {
      /* Reset both state S and cross-covariances P[X/Y,PX/PY/D0/D1] so the
       * first airborne optical-flow packet at >=38mm never triggers a giant
       * K_X = P[X,PX]/P[PX,PX] position teleport (seen in 191258/191358.csv). */
      posholdResetHorizontalStateAndCov(&coreData, false);
    } else {
      coreData.S[KC_STATE_X] = 0.0f;
      coreData.S[KC_STATE_Y] = 0.0f;
      coreData.S[KC_STATE_PX] = 0.0f;
      coreData.S[KC_STATE_PY] = 0.0f;
    }
  }

  kalmanCorePredict(&coreData, thrustAverage, &accAverage, &gyroAverage, dt, quadIsFlying);

  if (get_flight_mode() == POSHOLD_MODE) {
    const poshold_phase_t phPhase = posholdRuntimeGetPhase();
    if ((phPhase == POSHOLD_PHASE_GROUND || phPhase == POSHOLD_PHASE_SPINUP) &&
        posholdFlatOnGround) {
      posholdResetHorizontalStateAndCov(&coreData, true);
      /* On quiet pre-spinup ground, align EKF roll/pitch to true accelerometer gravity
       * minus learned IMU-to-thrust-plane bias (NEVER force roll=0, pitch=0 on tilted
       * skids/floors!). During 300ms motor SPINUP, preserve that gravity-aligned attitude
       * via bias-zeroed gyro integration immune to motor frame vibration. */
      if (phPhase == POSHOLD_PHASE_GROUND && posholdGndAccValid) {
        const float gxRaw = posholdGndAccFilt.x - posholdHoverAccBiasX;
        const float gyRaw = posholdGndAccFilt.y - posholdHoverAccBiasY;
        const float gzRaw = posholdGndAccFilt.z;
        const float gNorm = sqrtf(gxRaw * gxRaw + gyRaw * gyRaw + gzRaw * gzRaw);
        if (gNorm > 6.0f) {
          const float gx = gxRaw / gNorm;
          const float gy = gyRaw / gNorm;
          const float gz = gzRaw / gNorm;
          const float q0 = coreData.q[0];
          const float q1 = coreData.q[1];
          const float q2 = coreData.q[2];
          const float q3 = coreData.q[3];
          const float yawRad =
              atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
          const float rollEuler = atan2f(gy, gz);
          const float pitchEuler = -atan2f(gx, sqrtf(gy * gy + gz * gz));
          const float cy = cosf(0.5f * yawRad);
          const float sy = sinf(0.5f * yawRad);
          const float cp = cosf(0.5f * pitchEuler);
          const float sp = sinf(0.5f * pitchEuler);
          const float cr = cosf(0.5f * rollEuler);
          const float sr = sinf(0.5f * rollEuler);
          float tq0 = cy * cp * cr + sy * sp * sr;
          float tq1 = cy * cp * sr - sy * sp * cr;
          float tq2 = cy * sp * cr + sy * cp * sr;
          float tq3 = sy * cp * cr - cy * sp * sr;
          if ((q0 * tq0 + q1 * tq1 + q2 * tq2 + q3 * tq3) < 0.0f) {
            tq0 = -tq0;
            tq1 = -tq1;
            tq2 = -tq2;
            tq3 = -tq3;
          }
          const float a = 0.16f;
          const float nq0 = (1.0f - a) * q0 + a * tq0;
          const float nq1 = (1.0f - a) * q1 + a * tq1;
          const float nq2 = (1.0f - a) * q2 + a * tq2;
          const float nq3 = (1.0f - a) * q3 + a * tq3;
          const float qNorm = sqrtf(nq0 * nq0 + nq1 * nq1 + nq2 * nq2 + nq3 * nq3);
          if (qNorm > 1e-6f) {
            coreData.q[0] = nq0 / qNorm;
            coreData.q[1] = nq1 / qNorm;
            coreData.q[2] = nq2 / qNorm;
            coreData.q[3] = nq3 / qNorm;
          }
        }
      }
    }
  }

  return true;
}


static bool updateQueuedMeasurments(const Axis3f *gyro, const uint32_t tick) {
  bool doneUpdate = false;
  /**
   * Sensor measurements can come in sporadically and faster than the stabilizer loop frequency,
   * we therefore consume all measurements since the last loop, rather than accumulating
   */

  tofMeasurement_t tof;
  while (stateEstimatorHasTOFPacket(&tof))
  {
    kalmanCoreUpdateWithTof(&coreData, &tof);
    lastTofUpdateTick = xTaskGetTickCount();
    doneUpdate = true;
  }

  yawErrorMeasurement_t yawError;
  while (stateEstimatorHasYawErrorPacket(&yawError))
  {
    kalmanCoreUpdateWithYawError(&coreData, &yawError);
    doneUpdate = true;
  }

  heightMeasurement_t height;
  while (stateEstimatorHasHeightPacket(&height))
  {
    kalmanCoreUpdateWithAbsoluteHeight(&coreData, &height);
    doneUpdate = true;
  }

  distanceMeasurement_t dist;
  while (stateEstimatorHasDistanceMeasurement(&dist))
  {
    kalmanCoreUpdateWithDistance(&coreData, &dist);
    doneUpdate = true;
  }

  positionMeasurement_t pos;
  while (stateEstimatorHasPositionMeasurement(&pos))
  {
    kalmanCoreUpdateWithPosition(&coreData, &pos);
    doneUpdate = true;
  }

  poseMeasurement_t pose;
  while (stateEstimatorHasPoseMeasurement(&pose))
  {
    kalmanCoreUpdateWithPose(&coreData, &pose);
    doneUpdate = true;
  }

  tdoaMeasurement_t tdoa;
  while (stateEstimatorHasTDOAPacket(&tdoa))
  {
    kalmanCoreUpdateWithTDOA(&coreData, &tdoa);
    doneUpdate = true;
  }

  flowMeasurement_t flow;
  while (stateEstimatorHasFlowPacket(&flow))
  {
    bool skipNearGroundFlow = false;
    Axis3f winGyroDegS = *gyro;
    if (get_flight_mode() == POSHOLD_MODE) {
      xSemaphoreTake(dataMutex, portMAX_DELAY);
      if (posholdFlowWinGyroCount > 0U) {
        const float invN = 1.0f / (float)posholdFlowWinGyroCount;
        winGyroDegS.x = posholdFlowWinGyroSum.x * invN;
        winGyroDegS.y = posholdFlowWinGyroSum.y * invN;
        winGyroDegS.z = posholdFlowWinGyroSum.z * invN;
        posholdFlowWinGyroSum = (Axis3f){.axis = {0}};
        posholdFlowWinGyroCount = 0U;
      }
      xSemaphoreGive(dataMutex);
      winGyroDegS.x -= posholdGyroBiasDegS.x;
      winGyroDegS.y -= posholdGyroBiasDegS.y;
      winGyroDegS.z -= posholdGyroBiasDegS.z;

      const poshold_phase_t phPhase = posholdRuntimeGetPhase();
      /* Skip out-of-focus near-field (<26mm) PMW3901 ground-blur bursts and flat-ground
       * accel-bias coupling while keeping lastFlowUpdateTick alive for health checks. */
      if ((phPhase == POSHOLD_PHASE_GROUND && posholdFlatOnGround) ||
          phPhase == POSHOLD_PHASE_SPINUP ||
          (phPhase == POSHOLD_PHASE_TAKEOFF && !posholdRuntimeIsTakeoffFlowReady())) {
        skipNearGroundFlow = true;
        posholdFlowRateFilterValid = false;
        posholdPrevFlowWinValid = false;
        posholdFlowOutlierStreakX = 0;
        posholdFlowOutlierStreakY = 0;
      } else {
        /* Shutter-proportional PMW3901 exposure-midpoint gyro alignment:
         * bright scenes (~1500us shutter) align directly to [t-10ms, t] (prevW=0),
         * dim scenes (8191us shutter) blend 35% of [t-20ms, t-10ms], and multi-frame
         * accumulated packets (dt>=16ms) use the already-accumulated gyro sum directly. */
        const Axis3f curWinGyro = winGyroDegS;
        if (posholdPrevFlowWinValid && flow.dt < 0.016f) {
          flowdeck_diag_t fdiagAlign = {0};
          flowdeckGetDiag(&fdiagAlign);
          const float shutterFrac =
              constrain(((float)fdiagAlign.shutter - 1500.0f) / 6691.0f, 0.0f, 1.0f);
          const float prevW = 0.35f * shutterFrac;
          winGyroDegS.x = (1.0f - prevW) * curWinGyro.x + prevW * posholdPrevFlowWinGyroDegS.x;
          winGyroDegS.y = (1.0f - prevW) * curWinGyro.y + prevW * posholdPrevFlowWinGyroDegS.y;
        }
        posholdPrevFlowWinGyroDegS = curWinGyro;
        posholdPrevFlowWinValid = true;
      }
    }
    lastFlowUpdateTick = xTaskGetTickCount();
    if (!skipNearGroundFlow) {
      if (get_flight_mode() == POSHOLD_MODE) {
        const float safeDt = (flow.dt > 0.002f) ? flow.dt : 0.010f;
        /* Physics-consistent 2-stage optical-flow innovation M-estimator across ALL lighting:
         * 1. Inside coreGate (+-7.5 px = +-0.85 m/s at 0.5m): w=1.0 (100% linear, zero asymmetric
         *    rectification of real hover drift + attitude oscillation).
         * 2. Isolated 1-frame correlation spike (|streak|==1, impossible under F=ma in 10ms):
         *    Cauchy rejection + R inflation across ALL shutter/squal regimes (195631 r282/315/416).
         * 3. Sustained >=2-frame physical gust/push (|streak|>=2): Convex Huber (no lockout). */
        const float zFlow = (coreData.S[KC_STATE_Z] < 0.042f) ? 0.042f : coreData.S[KC_STATE_Z];
        const poshold_phase_t flowPhase = posholdRuntimeGetPhase();
        const bool lowAltOrVertTrans = (flowPhase != POSHOLD_PHASE_HOVER) || (zFlow < 0.32f);
        const float minVelPriorStd = lowAltOrVertTrans ? 0.30f : 0.20f;
        const float r22Flow = (coreData.R[2][2] > 0.25f) ? coreData.R[2][2] : 0.25f;
        const float kPx = safeDt * (35.0f / (0.7950f * 0.10f));
        const float hPx = kPx * (r22Flow / zFlow);
        const float omegaxRad = winGyroDegS.x * DEG_TO_RAD;
        const float omegayRad = winGyroDegS.y * DEG_TO_RAD;
        const float predPxX = kPx * ((coreData.S[KC_STATE_PX] * r22Flow / zFlow) -
                                     POSHOLD_FLOW_OMEGA_FACTOR * omegayRad);
        const float predPxY = kPx * ((coreData.S[KC_STATE_PY] * r22Flow / zFlow) +
                                     POSHOLD_FLOW_OMEGA_FACTOR * omegaxRad);
        const float innovPxX = flow.dpixelx - predPxX;
        const float innovPxY = flow.dpixely - predPxY;
        const float velPriorStdX =
            fmaxf(sqrtf(fmaxf(coreData.P[KC_STATE_PX][KC_STATE_PX], 0.0f)), minVelPriorStd);
        const float velPriorStdY =
            fmaxf(sqrtf(fmaxf(coreData.P[KC_STATE_PY][KC_STATE_PY], 0.0f)), minVelPriorStd);
        const float rotPxX = 0.16f * fabsf(kPx * POSHOLD_FLOW_OMEGA_FACTOR * omegayRad);
        const float rotPxY = 0.16f * fabsf(kPx * POSHOLD_FLOW_OMEGA_FACTOR * omegaxRad);
        const float sigmaInnovX = sqrtf(flow.stdDevX * flow.stdDevX + rotPxX * rotPxX +
                                        (hPx * velPriorStdX) * (hPx * velPriorStdX));
        const float sigmaInnovY = sqrtf(flow.stdDevY * flow.stdDevY + rotPxY * rotPxY +
                                        (hPx * velPriorStdY) * (hPx * velPriorStdY));
        float wCauchyX = 1.0f;
        bool inflateStdX = false;
        const float coreGateX = fmaxf(3.0f * sigmaInnovX, 7.5f);
        if (fabsf(innovPxX) > coreGateX) {
          const int8_t signX = (innovPxX >= 0.0f) ? 1 : -1;
          if (posholdFlowOutlierStreakX * signX > 0) {
            if (posholdFlowOutlierStreakX < 20 && posholdFlowOutlierStreakX > -20) {
              posholdFlowOutlierStreakX += signX;
            }
          } else {
            posholdFlowOutlierStreakX = signX;
          }
          if (lowAltOrVertTrans ||
              posholdFlowOutlierStreakX >= 2 || posholdFlowOutlierStreakX <= -2) {
            wCauchyX = coreGateX / fabsf(innovPxX);
          } else {
            const float uX = (fabsf(innovPxX) - coreGateX) / fmaxf(0.75f * sigmaInnovX, 0.5f);
            wCauchyX = 1.0f / (1.0f + uX * uX);
            inflateStdX = true;
          }
        } else {
          posholdFlowOutlierStreakX = 0;
        }
        float wCauchyY = 1.0f;
        bool inflateStdY = false;
        const float coreGateY = fmaxf(3.0f * sigmaInnovY, 7.5f);
        if (fabsf(innovPxY) > coreGateY) {
          const int8_t signY = (innovPxY >= 0.0f) ? 1 : -1;
          if (posholdFlowOutlierStreakY * signY > 0) {
            if (posholdFlowOutlierStreakY < 20 && posholdFlowOutlierStreakY > -20) {
              posholdFlowOutlierStreakY += signY;
            }
          } else {
            posholdFlowOutlierStreakY = signY;
          }
          if (lowAltOrVertTrans ||
              posholdFlowOutlierStreakY >= 2 || posholdFlowOutlierStreakY <= -2) {
            wCauchyY = coreGateY / fabsf(innovPxY);
          } else {
            const float uY = (fabsf(innovPxY) - coreGateY) / fmaxf(0.75f * sigmaInnovY, 0.5f);
            wCauchyY = 1.0f / (1.0f + uY * uY);
            inflateStdY = true;
          }
        } else {
          posholdFlowOutlierStreakY = 0;
        }
        const float cleanPxX = predPxX + wCauchyX * innovPxX;
        const float cleanPxY = predPxY + wCauchyY * innovPxY;
        if (inflateStdX) {
          flow.stdDevX /= sqrtf(fmaxf(wCauchyX, 0.0025f));
        }
        if (inflateStdY) {
          flow.stdDevY /= sqrtf(fmaxf(wCauchyY, 0.0025f));
        }

        const float rawRateX = cleanPxX / safeDt;
        const float rawRateY = cleanPxY / safeDt;
        const float alpha = constrain(safeDt / (POSHOLD_FLOW_MATCHED_TAU_S + safeDt), 0.15f, 1.0f);
        if (!posholdFlowRateFilterValid) {
          posholdFiltFlowRateX = rawRateX;
          posholdFiltFlowRateY = rawRateY;
          posholdFiltFlowGyroDegS = winGyroDegS;
          posholdFlowRateFilterValid = true;
        } else {
          /* Identical-coefficient synchronous LPF on exposure-window pixel rate and
           * exposure-window gyro rate: 0.0 ms phase mismatch during pitch/roll maneuvers. */
          posholdFiltFlowRateX += alpha * (rawRateX - posholdFiltFlowRateX);
          posholdFiltFlowRateY += alpha * (rawRateY - posholdFiltFlowRateY);
          posholdFiltFlowGyroDegS.x += alpha * (winGyroDegS.x - posholdFiltFlowGyroDegS.x);
          posholdFiltFlowGyroDegS.y += alpha * (winGyroDegS.y - posholdFiltFlowGyroDegS.y);
          posholdFiltFlowGyroDegS.z = winGyroDegS.z;
        }
        flow.dpixelx = posholdFiltFlowRateX * safeDt;
        flow.dpixely = posholdFiltFlowRateY * safeDt;
        posholdLastFlowStdPx = 0.5f * (flow.stdDevX + flow.stdDevY);
        kalmanCoreUpdateWithFlow(&coreData, &flow, &posholdFiltFlowGyroDegS);
      } else {
        kalmanCoreUpdateWithFlow(&coreData, &flow, gyro);
      }
      posholdFlowUpdatedThisStep = true;
      doneUpdate = true;
    }
  }

  if (get_flight_mode() == POSHOLD_MODE && !posholdFlowUpdatedThisStep) {
    /* Roll the 10ms gyro exposure window forward across skipped low-squal PMW3901 polls
     * (151305.csv r49..52) so the next valid 0xB0 frame pairs strictly with its own 10ms gyro. */
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    if (posholdFlowWinGyroCount >= 12U) {
      const float invN = 1.0f / (float)posholdFlowWinGyroCount;
      posholdPrevFlowWinGyroDegS.x = posholdFlowWinGyroSum.x * invN - posholdGyroBiasDegS.x;
      posholdPrevFlowWinGyroDegS.y = posholdFlowWinGyroSum.y * invN - posholdGyroBiasDegS.y;
      posholdPrevFlowWinGyroDegS.z = posholdFlowWinGyroSum.z * invN - posholdGyroBiasDegS.z;
      posholdPrevFlowWinValid = true;
      posholdFlowWinGyroSum = (Axis3f){.axis = {0}};
      posholdFlowWinGyroCount = 0U;
      if (lastFlowUpdateTick == 0U ||
          ((uint32_t)(xTaskGetTickCount() - lastFlowUpdateTick) > (uint32_t)M2T(65))) {
        posholdFlowRateFilterValid = false;
      }
    }
    xSemaphoreGive(dataMutex);
  }

  // sweepAngleMeasurement_t angles;
  // while (stateEstimatorHasSweepAnglesPacket(&angles))
  // {
  //   kalmanCoreUpdateWithSweepAngles(&coreData, &angles, tick);
  //   doneUpdate = true;
  // }

  return doneUpdate;
}

// Called when this estimator is activated
void estimatorKalmanInit(void) {
  xQueueReset(distDataQueue);
  xQueueReset(posDataQueue);
  xQueueReset(poseDataQueue);
  xQueueReset(tdoaDataQueue);
  xQueueReset(flowDataQueue);
  xQueueReset(tofDataQueue);

  xSemaphoreTake(dataMutex, portMAX_DELAY);
  accAccumulator = (Axis3f){.axis={0}};
  gyroAccumulator = (Axis3f){.axis={0}};
  thrustAccumulator = 0;
  baroAslAccumulator = 0;

  accAccumulatorCount = 0;
  gyroAccumulatorCount = 0;
  thrustAccumulatorCount = 0;
  baroAccumulatorCount = 0;
  xSemaphoreGive(dataMutex);

  kalmanCoreInit(&coreData);
  posholdGyroBiasDegS = (Axis3f){.axis={0}};
  posholdFlowWinGyroSum = (Axis3f){.axis={0}};
  posholdFlowWinGyroCount = 0U;
  posholdPrevFlowWinGyroDegS = (Axis3f){.axis={0}};
  posholdPrevFlowWinValid = false;
  posholdFiltFlowRateX = 0.0f;
  posholdFiltFlowRateY = 0.0f;
  posholdFiltFlowGyroDegS = (Axis3f){.axis={0}};
  posholdFlowRateFilterValid = false;
  posholdPredQuatValid = false;
  posholdGndAccFilt = (Axis3f){.x = 0.0f, .y = 0.0f, .z = GRAVITY_MAGNITUDE};
  posholdGndAccValid = false;
  posholdFlowUpdatedThisStep = false;
  posholdFlatOnGround = true;
  lastTofUpdateTick = 0;
  lastFlowUpdateTick = 0;
}

uint32_t estimatorKalmanGetLastTofTick(void)
{
  return lastTofUpdateTick;
}

uint32_t estimatorKalmanGetLastFlowTick(void)
{
  return lastFlowUpdateTick;
}

void estimatorKalmanRequestXYReset(void)
{
  resetXYRequested = true;
}

static bool appendMeasurement(xQueueHandle queue, void *measurement)
{
  portBASE_TYPE result;
  bool isInInterrupt = 0; //TODO:= (SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk) != 0;

  if (isInInterrupt) {
    portBASE_TYPE xHigherPriorityTaskWoken = pdFALSE;
    result = xQueueSendFromISR(queue, measurement, &xHigherPriorityTaskWoken);
    if(xHigherPriorityTaskWoken == pdTRUE)
    {
      portYIELD();
    }
  } else {
    result = xQueueSend(queue, measurement, 0);
  }

  if (result == pdTRUE) {
    STATS_CNT_RATE_EVENT(&measurementAppendedCounter);
    return true;
  } else {
    STATS_CNT_RATE_EVENT(&measurementNotAppendedCounter);
    return true;
  }
}

bool estimatorKalmanEnqueueTDOA(const tdoaMeasurement_t *uwb)
{
  ASSERT(isInit);
  return appendMeasurement(tdoaDataQueue, (void *)uwb);
}

bool estimatorKalmanEnqueuePosition(const positionMeasurement_t *pos)
{
  ASSERT(isInit);
  return appendMeasurement(posDataQueue, (void *)pos);
}

bool estimatorKalmanEnqueuePose(const poseMeasurement_t *pose)
{
  ASSERT(isInit);
  return appendMeasurement(poseDataQueue, (void *)pose);
}

bool estimatorKalmanEnqueueDistance(const distanceMeasurement_t *dist)
{
  ASSERT(isInit);
  return appendMeasurement(distDataQueue, (void *)dist);
}

bool estimatorKalmanEnqueueFlow(const flowMeasurement_t *flow)
{
  // A flow measurement (dnx,  dny) [accumulated pixels]
  ASSERT(isInit);
  return appendMeasurement(flowDataQueue, (void *)flow);
}

bool estimatorKalmanEnqueueTOF(const tofMeasurement_t *tof)
{
  // A distance (distance) [m] to the ground along the z_B axis.
  ASSERT(isInit);
  return appendMeasurement(tofDataQueue, (void *)tof);
}

bool estimatorKalmanEnqueueAbsoluteHeight(const heightMeasurement_t *height)
{
  // A distance (height) [m] to the ground along the z axis.
  ASSERT(isInit);
  return appendMeasurement(heightDataQueue, (void *)height);
}

bool estimatorKalmanEnqueueYawError(const yawErrorMeasurement_t* error)
{
  ASSERT(isInit);
  return appendMeasurement(yawErrorDataQueue, (void *)error);
}

// bool estimatorKalmanEnqueueSweepAngles(const sweepAngleMeasurement_t *angles)
// {
//   ASSERT(isInit);
//   return appendMeasurement(sweepAnglesDataQueue, (void *)angles);
// }

bool estimatorKalmanTest(void)
{
  return isInit;
}

void estimatorKalmanGetEstimatedPos(point_t* pos) {
  pos->x = coreData.S[KC_STATE_X];
  pos->y = coreData.S[KC_STATE_Y];
  pos->z = coreData.S[KC_STATE_Z];
}

void estimatorKalmanGetEstimatedRot(float * rotationMatrix) {
  memcpy(rotationMatrix, coreData.R, 9*sizeof(float));
}

// Temporary development groups
LOG_GROUP_START(kalman_states)
  LOG_ADD(LOG_FLOAT, ox, &coreData.S[KC_STATE_X])
  LOG_ADD(LOG_FLOAT, oy, &coreData.S[KC_STATE_Y])
  LOG_ADD(LOG_FLOAT, vx, &coreData.S[KC_STATE_PX])
  LOG_ADD(LOG_FLOAT, vy, &coreData.S[KC_STATE_PY])
LOG_GROUP_STOP(kalman_states)


// Stock log groups
LOG_GROUP_START(kalman)
  LOG_ADD(LOG_UINT8, inFlight, &quadIsFlying)
  LOG_ADD(LOG_FLOAT, stateX, &coreData.S[KC_STATE_X])
  LOG_ADD(LOG_FLOAT, stateY, &coreData.S[KC_STATE_Y])
  LOG_ADD(LOG_FLOAT, stateZ, &coreData.S[KC_STATE_Z])
  LOG_ADD(LOG_FLOAT, statePX, &coreData.S[KC_STATE_PX])
  LOG_ADD(LOG_FLOAT, statePY, &coreData.S[KC_STATE_PY])
  LOG_ADD(LOG_FLOAT, statePZ, &coreData.S[KC_STATE_PZ])
  LOG_ADD(LOG_FLOAT, stateD0, &coreData.S[KC_STATE_D0])
  LOG_ADD(LOG_FLOAT, stateD1, &coreData.S[KC_STATE_D1])
  LOG_ADD(LOG_FLOAT, stateD2, &coreData.S[KC_STATE_D2])
  LOG_ADD(LOG_FLOAT, varX, &coreData.P[KC_STATE_X][KC_STATE_X])
  LOG_ADD(LOG_FLOAT, varY, &coreData.P[KC_STATE_Y][KC_STATE_Y])
  LOG_ADD(LOG_FLOAT, varZ, &coreData.P[KC_STATE_Z][KC_STATE_Z])
  LOG_ADD(LOG_FLOAT, varPX, &coreData.P[KC_STATE_PX][KC_STATE_PX])
  LOG_ADD(LOG_FLOAT, varPY, &coreData.P[KC_STATE_PY][KC_STATE_PY])
  LOG_ADD(LOG_FLOAT, varPZ, &coreData.P[KC_STATE_PZ][KC_STATE_PZ])
  LOG_ADD(LOG_FLOAT, varD0, &coreData.P[KC_STATE_D0][KC_STATE_D0])
  LOG_ADD(LOG_FLOAT, varD1, &coreData.P[KC_STATE_D1][KC_STATE_D1])
  LOG_ADD(LOG_FLOAT, varD2, &coreData.P[KC_STATE_D2][KC_STATE_D2])
  LOG_ADD(LOG_FLOAT, q0, &coreData.q[0])
  LOG_ADD(LOG_FLOAT, q1, &coreData.q[1])
  LOG_ADD(LOG_FLOAT, q2, &coreData.q[2])
  LOG_ADD(LOG_FLOAT, q3, &coreData.q[3])

  STATS_CNT_RATE_LOG_ADD(rtUpdate, &updateCounter)
  STATS_CNT_RATE_LOG_ADD(rtPred, &predictionCounter)
  STATS_CNT_RATE_LOG_ADD(rtBaro, &baroUpdateCounter)
  STATS_CNT_RATE_LOG_ADD(rtFinal, &finalizeCounter)
  STATS_CNT_RATE_LOG_ADD(rtApnd, &measurementAppendedCounter)
  STATS_CNT_RATE_LOG_ADD(rtRej, &measurementNotAppendedCounter)
LOG_GROUP_STOP(kalman)

PARAM_GROUP_START(kalman)
  PARAM_ADD(PARAM_UINT8, resetEstimation, &coreData.resetEstimation)
  PARAM_ADD(PARAM_UINT8, quadIsFlying, &quadIsFlying)
PARAM_GROUP_STOP(kalman)
