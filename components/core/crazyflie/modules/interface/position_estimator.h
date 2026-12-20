/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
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
 *
 */
#ifndef POSITION_ESTIMATOR_H_
#define POSITION_ESTIMATOR_H_

#include <stdbool.h>
#include <stdint.h>
#include "stabilizer_types.h"

typedef enum {
  ALT_SENSOR_CFG_NONE      = 0,
  ALT_SENSOR_CFG_BARO_ONLY = 1,
  ALT_SENSOR_CFG_TOF_ONLY  = 2,
  ALT_SENSOR_CFG_BARO_TOF  = 3,
} alt_sensor_cfg_t;

void positionEstimate(state_t* estimate, const sensorData_t* sensorData, const tofMeasurement_t* tofMeasurement, float dt, uint32_t tick);
void positionUpdateVelocity(float accWZ, float dt);
void positionEstimatorAltitudeEnableRobustFusion(bool enable);
void positionEstimatorAltitudeConfigureSensors(bool hasBaro, bool hasTof);
alt_sensor_cfg_t positionEstimatorAltitudeGetSensorConfig(void);
bool positionEstimatorAltitudeIsReady(void);
bool positionEstimatorAltitudeIsTofActive(void);
bool positionEstimatorAltitudeIsTofRangeExceeded(void);
void positionEstimatorAltitudeNotifyGroundState(bool onGroundMotorsOff);
bool positionEstimatorAltitudeBarometerIsPrimary(void);
bool positionEstimatorAltitudeGetRelativeHeight(float *heightMeters);
bool positionEstimatorAltitudeGetFilteredBaroRelative(float *heightMeters);
void positionEstimatorAltitudeRequestRelativeReset(void);

#endif /* POSITION_ESTIMATOR_H_ */
