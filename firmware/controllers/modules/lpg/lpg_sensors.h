/**
 * @file lpg_sensors.h
 */

#pragma once

#include "sensor_type.h"

void initLpgSensors();
void deinitLpgSensors();

// Raw input voltage of an analog LPG sensor that is wired to an ADC channel, NAN otherwise.
float getLpgSensorVoltage(SensorType type);
