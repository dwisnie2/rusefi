/**
 * @file lpg_sensors.cpp
 * @brief Gas pressure, LPG MAP, gas/reducer NTC temperatures and tank level inputs.
 */

#include "pch.h"

#include "lpg_sensors.h"
#include "adc_subscription.h"
#include "functional_sensor.h"
#include "linear_func.h"
#include "thermistor_func.h"

// Limits are wide on purpose: open/short detection uses the configurable LPG voltage thresholds.
static constexpr float LPG_PRESSURE_MIN_KPA = -1000;
static constexpr float LPG_PRESSURE_MAX_KPA = 10000;

struct LpgTankLevelFunc final : public SensorConverter {
	SensorResult convert(float volts) const override {
		return interpolate2d(volts, config->lpgTankLevelVoltBins, config->lpgTankLevelValues);
	}
};

static LinearFunc lpgPressureFunc;
static FunctionalSensor lpgPressureSensor(SensorType::LpgPressure, MS2NT(50));

static LinearFunc lpgMapFunc;
static FunctionalSensor lpgMapSensor(SensorType::LpgManifoldPressure, MS2NT(50));

static thermistor_t lpgGasTempFunc;
static FunctionalSensor lpgGasTempSensor(SensorType::LpgGasTemperature, MS2NT(10));

static thermistor_t lpgReducerTempFunc;
static FunctionalSensor lpgReducerTempSensor(SensorType::LpgReducerTemperature, MS2NT(10));

static LpgTankLevelFunc lpgTankLevelFunc;
static FunctionalSensor lpgTankLevelSensor(SensorType::LpgTankLevel, MS2NT(500));

static void initLpgLinear(LinearFunc& func, FunctionalSensor& sensor, const linear_sensor_s& cfg) {
	if (!isAdcChannelValid(cfg.hwChannel)) {
		return;
	}

	func.configure(cfg.v1, cfg.value1, cfg.v2, cfg.value2, LPG_PRESSURE_MIN_KPA, LPG_PRESSURE_MAX_KPA);
	sensor.setFunction(func);
	AdcSubscription::SubscribeSensor(sensor, cfg.hwChannel, /*lowpassCutoff*/ 10);
	sensor.Register();
}

static void initLpgThermistor(const char* msg, thermistor_t& func, FunctionalSensor& sensor, ThermistorConf& cfg) {
	if (!isAdcChannelValid(cfg.adcChannel)) {
		return;
	}

	if (cfg.config.tempC_1 >= cfg.config.tempC_2 || cfg.config.tempC_2 >= cfg.config.tempC_3) {
		warning(ObdCode::OBD_ThermistorConfig, "%s: thermistor temperatures must be in ascending order", msg);
		return;
	}

	func.get<resist>().configure(5.0f, cfg.config.bias_resistor, /*isPulldown*/ false);
	func.get<therm>().configure(cfg.config);
	sensor.setFunction(func);
	AdcSubscription::SubscribeSensor(sensor, cfg.adcChannel, /*lowpassCutoff*/ 2);
	sensor.Register();
}

void initLpgSensors() {
	initLpgLinear(lpgPressureFunc, lpgPressureSensor, engineConfiguration->lpgPressureSensor);
	initLpgLinear(lpgMapFunc, lpgMapSensor, engineConfiguration->lpgMapSensor);
	initLpgThermistor("LPG gas temp", lpgGasTempFunc, lpgGasTempSensor, engineConfiguration->lpgGasTempSensor);
	initLpgThermistor("LPG reducer temp", lpgReducerTempFunc, lpgReducerTempSensor, engineConfiguration->lpgReducerTempSensor);

	if (isAdcChannelValid(engineConfiguration->lpgTankLevelChannel)) {
		lpgTankLevelSensor.setFunction(lpgTankLevelFunc);
		// tank slosh is filtered by LpgController with its configurable time constant
		AdcSubscription::SubscribeSensor(lpgTankLevelSensor, engineConfiguration->lpgTankLevelChannel, /*lowpassCutoff*/ 10);
		lpgTankLevelSensor.Register();
	}
}

void deinitLpgSensors() {
	AdcSubscription::UnsubscribeSensor(lpgPressureSensor, engineConfiguration->lpgPressureSensor.hwChannel);
	AdcSubscription::UnsubscribeSensor(lpgMapSensor, engineConfiguration->lpgMapSensor.hwChannel);
	AdcSubscription::UnsubscribeSensor(lpgGasTempSensor, engineConfiguration->lpgGasTempSensor.adcChannel);
	AdcSubscription::UnsubscribeSensor(lpgReducerTempSensor, engineConfiguration->lpgReducerTempSensor.adcChannel);
	AdcSubscription::UnsubscribeSensor(lpgTankLevelSensor, engineConfiguration->lpgTankLevelChannel);
}

float getLpgSensorVoltage(SensorType type) {
	switch (type) {
	case SensorType::LpgPressure:
		return isAdcChannelValid(engineConfiguration->lpgPressureSensor.hwChannel) ? lpgPressureSensor.getRaw() : NAN;
	case SensorType::LpgManifoldPressure:
		return isAdcChannelValid(engineConfiguration->lpgMapSensor.hwChannel) ? lpgMapSensor.getRaw() : NAN;
	case SensorType::LpgGasTemperature:
		return isAdcChannelValid(engineConfiguration->lpgGasTempSensor.adcChannel) ? lpgGasTempSensor.getRaw() : NAN;
	case SensorType::LpgReducerTemperature:
		return isAdcChannelValid(engineConfiguration->lpgReducerTempSensor.adcChannel) ? lpgReducerTempSensor.getRaw() : NAN;
	default:
		return NAN;
	}
}
