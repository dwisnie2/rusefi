#pragma once

#include "lpg_controller.h"

inline LpgController& getLpg() {
	return engine->module<LpgController>().unmock();
}

// four cylinder 1-3-4-2, every LPG output assigned, warm engine, no LPG sensors
inline void configureLpgForTest() {
	engineConfiguration->cylindersCount = 4;
	engineConfiguration->firingOrder = FO_1_3_4_2;
	engineConfiguration->lpgEnabled = true;
	engineConfiguration->lpgValvePin = Gpio::D10;
	engineConfiguration->lpgTankValvePin = Gpio::Unassigned;
	for (size_t i = 0; i < MAX_CYLINDER_COUNT; i++) {
		engineConfiguration->lpgInjectionPins[i] = Gpio::D12;
	}
	engineConfiguration->lpgSwitchPin = Gpio::D9;
	engineConfiguration->lpgSwitchPinMode = PI_DEFAULT;

	config->lpgStartupMode = lpg_startup_mode_e::AlwaysLpg;
	config->lpgSwitchDelayAfterStart = 0;
	config->lpgWarmStartDelay = 0;
	config->lpgMinCoolantTemp = 35;
	config->lpgTempHysteresis = 5;
	config->lpgSwitchMinRpm = 1000;
	config->lpgSwitchMaxRpm = 4000;
	config->lpgSwitchMaxMap = 90;
	config->lpgPrimingDuration = 500;
	config->lpgTankValveLead = 100;
	config->lpgCylinderSwitchDelayCycles = 1;
	config->lpgOverlapCycles = 0;
	config->lpgFaultDebounceMs = 1000;
	config->lpgSensorFaultDebounceMs = 500;
	config->lpgMinDeltaP = 50;
	config->lpgMaxDeltaP = 250;
	config->lpgPressureMode = lpg_pressure_mode_e::Absolute;
	config->lpgMapSource = lpg_map_source_e::EngineMap;

	Sensor::setMockValue(SensorType::Clt, 90);
	Sensor::setMockValue(SensorType::Map, 40);

	getLpg().onIgnitionStateChanged(true);
}

inline void lpgTestRunEngine(float rpm) {
	engine->rpmCalculator.setRpmValue(rpm);
	engine->triggerCentral.triggerState.setShaftSynchronized(rpm > 0);
}

inline void lpgTick(int ms) {
	advanceTimeUs(ms * 1000);
	getLpg().onFastCallback();
}

// off -> priming -> switching -> active with the test revolution counter
inline void bringLpgToActive() {
	auto& lpg = getLpg();
	configureLpgForTest();
	lpgTestRunEngine(2000);
	lpg.setRevolutionCounterForUnitTest(0);
	lpgTick(10);
	ASSERT_EQ(LpgState::ValvePriming, lpg.getState());
	lpgTick(600);
	ASSERT_EQ(LpgState::Switching, lpg.getState());
	lpg.setRevolutionCounterForUnitTest(100);
	lpgTick(10);
	ASSERT_EQ(LpgState::Active, lpg.getState());
}
