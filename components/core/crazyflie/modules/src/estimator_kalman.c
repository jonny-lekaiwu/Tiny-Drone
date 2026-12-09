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
static Axis3f posholdFlowGyroLp1DegS;
static Axis3f posholdFlowGyroDegS;
static bool posholdFlowGyroValid = false;
static bool posholdFlowUpdatedThisStep = false;
static bool posholdFlatOnGround = true;

#define POSHOLD_GYRO_BIAS_MAX_DPS     3.5f
#define POSHOLD_GYRO_GND_QUIET_DPS    3.5f
#define POSHOLD_GYRO_GND_TAU_S        0.50f
#define POSHOLD_GYRO_BIAS_KB          0.15f
#define POSHOLD_FLOW_GYRO_IIR_ALPHA   0.34f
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

  STATIC_MEM_TASK_CREATE(kalmanTask, kalmanTask, KALMAN_TASK_NAME, NULL, KALMAN_TASK_PRI);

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
      if (get_flight_mode() == POSHOLD_MODE && posholdFlowGyroValid) {
        gyro = posholdFlowGyroDegS;
      } else {
        xSemaphoreTake(dataMutex, portMAX_DELAY);
        memcpy(&gyro, &gyroSnapshot, sizeof(gyro));
        xSemaphoreGive(dataMutex);
      }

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
        posholdGyroBiasDegS.x = constrain(
            posholdGyroBiasDegS.x - (POSHOLD_GYRO_BIAS_KB * v0 * RAD_TO_DEG),
            -POSHOLD_GYRO_BIAS_MAX_DPS, POSHOLD_GYRO_BIAS_MAX_DPS);
        posholdGyroBiasDegS.y = constrain(
            posholdGyroBiasDegS.y - (POSHOLD_GYRO_BIAS_KB * v1 * RAD_TO_DEG),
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
    core->P[s][s] = 1e-4f;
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
      /* True when resting on a normal flat floor (<~8 deg raw gravity tilt),
       * false when tipped on an obstacle (>12 deg pre-takeoff interlock still trips). */
      posholdFlatOnGround =
          (fabsf(accAverage.x) < 1.35f && fabsf(accAverage.y) < 1.35f &&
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
      }
    }
    gyroAverage.x -= posholdGyroBiasDegS.x * DEG_TO_RAD;
    gyroAverage.y -= posholdGyroBiasDegS.y * DEG_TO_RAD;
    gyroAverage.z -= posholdGyroBiasDegS.z * DEG_TO_RAD;
    const float corrDegX = gyroAverage.x * RAD_TO_DEG;
    const float corrDegY = gyroAverage.y * RAD_TO_DEG;
    const float corrDegZ = gyroAverage.z * RAD_TO_DEG;
    if (!posholdFlowGyroValid) {
      posholdFlowGyroLp1DegS.x = corrDegX;
      posholdFlowGyroLp1DegS.y = corrDegY;
      posholdFlowGyroLp1DegS.z = corrDegZ;
      posholdFlowGyroDegS = posholdFlowGyroLp1DegS;
      posholdFlowGyroValid = true;
    } else {
      /* Phase-match gyro rate compensation to flowdeck_v1v2's 2-pole LTI IIR (alpha=0.34)
       * so pitch/roll rotational flow cancels with zero phase-lag velocity transients. */
      posholdFlowGyroLp1DegS.x += POSHOLD_FLOW_GYRO_IIR_ALPHA * (corrDegX - posholdFlowGyroLp1DegS.x);
      posholdFlowGyroLp1DegS.y += POSHOLD_FLOW_GYRO_IIR_ALPHA * (corrDegY - posholdFlowGyroLp1DegS.y);
      posholdFlowGyroLp1DegS.z = corrDegZ;
      posholdFlowGyroDegS.x += POSHOLD_FLOW_GYRO_IIR_ALPHA * (posholdFlowGyroLp1DegS.x - posholdFlowGyroDegS.x);
      posholdFlowGyroDegS.y += POSHOLD_FLOW_GYRO_IIR_ALPHA * (posholdFlowGyroLp1DegS.y - posholdFlowGyroDegS.y);
      posholdFlowGyroDegS.z = corrDegZ;
    }
  } else {
    posholdFlowGyroValid = false;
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
      /* Keep EKF roll/pitch aligned to true gravity vertical (0,0), zero Z/PZ
       * ground bias (eliminating -0.14 m/s false sink that caused liftoff thrust
       * catapult), and keep XY/velocity covariance conditioned on the floor. */
      posholdResetHorizontalStateAndCov(&coreData, true);
      const float q0 = coreData.q[0];
      const float q1 = coreData.q[1];
      const float q2 = coreData.q[2];
      const float q3 = coreData.q[3];
      const float yawRad =
          atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
      float cq = cosf(0.5f * yawRad);
      float sq = sinf(0.5f * yawRad);
      if ((q0 * cq + q3 * sq) < 0.0f) {
        cq = -cq;
        sq = -sq;
      }
      const float a = 0.08f;
      const float nq0 = (1.0f - a) * q0 + a * cq;
      const float nq1 = (1.0f - a) * q1;
      const float nq2 = (1.0f - a) * q2;
      const float nq3 = (1.0f - a) * q3 + a * sq;
      const float qNorm = sqrtf(nq0 * nq0 + nq1 * nq1 + nq2 * nq2 + nq3 * nq3);
      if (qNorm > 1e-6f) {
        coreData.q[0] = nq0 / qNorm;
        coreData.q[1] = nq1 / qNorm;
        coreData.q[2] = nq2 / qNorm;
        coreData.q[3] = nq3 / qNorm;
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
    if (get_flight_mode() == POSHOLD_MODE) {
      const poshold_phase_t phPhase = posholdRuntimeGetPhase();
      /* Skip out-of-focus near-field (<45mm) PMW3901 ground-blur bursts and flat-ground
       * accel-bias coupling while keeping lastFlowUpdateTick alive for health checks. */
      if ((phPhase == POSHOLD_PHASE_GROUND && posholdFlatOnGround) ||
          phPhase == POSHOLD_PHASE_SPINUP ||
          (phPhase == POSHOLD_PHASE_TAKEOFF && !posholdRuntimeIsTakeoffFlowReady())) {
        skipNearGroundFlow = true;
      }
    }
    lastFlowUpdateTick = xTaskGetTickCount();
    if (!skipNearGroundFlow) {
      kalmanCoreUpdateWithFlow(&coreData, &flow, gyro);
      posholdFlowUpdatedThisStep = true;
      doneUpdate = true;
    }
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
  posholdFlowGyroDegS = (Axis3f){.axis={0}};
  posholdFlowGyroValid = false;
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
