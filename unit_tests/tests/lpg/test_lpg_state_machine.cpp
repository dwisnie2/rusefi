#include "pch.h"

#include "lpg_test_util.h"

static void setDeltaP(float deltaP) {
	// absolute gas pressure sensor, engine MAP is 40 kPa in configureLpgForTest()
	Sensor::setMockValue(SensorType::LpgPressure, 40 + deltaP);
}

static void pressButton(int holdMs) {
	setMockState(engineConfiguration->lpgSwitchPin, true);
	for (int elapsed = 0; elapsed < holdMs; elapsed += 20) {
		lpgTick(20);
	}
	setMockState(engineConfiguration->lpgSwitchPin, false);
	lpgTick(20);
	lpgTick(60);
}

TEST(LpgStateMachine, ColdEngineWaitsThenPrimesAndSwitchesSequentially) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	Sensor::setMockValue(SensorType::Clt, 20);
	setDeltaP(10);
	lpgTestRunEngine(2000);
	lpg.setRevolutionCounterForUnitTest(0);

	lpgTick(10);
	EXPECT_EQ(LpgState::WaitConditions, lpg.getState());
	EXPECT_EQ((uint8_t)LpgWaitReason::CoolantTemp, lpg.lpgWaitReason);
	EXPECT_FALSE(lpg.lpgValveOpen);
	EXPECT_FALSE(lpg.isLpgInjectionActive());

	// coolant reaches the threshold: the valve opens while petrol is still injected
	Sensor::setMockValue(SensorType::Clt, 36);
	lpgTick(10);
	EXPECT_EQ(LpgState::ValvePriming, lpg.getState());
	EXPECT_TRUE(lpg.lpgValveOpen);
	EXPECT_FALSE(lpg.isLpgInjectionActive());
	for (size_t cylinder = 0; cylinder < 4; cylinder++) {
		EXPECT_EQ(LpgCylinderMode::Petrol, lpg.getCylinderMode(cylinder));
	}

	// no gas pressure yet: the low pressure check is suspended while priming
	lpgTick(300);
	EXPECT_EQ(LpgState::ValvePriming, lpg.getState());
	EXPECT_EQ(LpgFault::None, lpg.getFault());

	setDeltaP(120);
	lpgTick(250);
	ASSERT_EQ(LpgState::Switching, lpg.getState());
	EXPECT_TRUE(lpg.isLpgInjectionActive());

	// firing order 1-3-4-2 is cylinders 0, 2, 3, 1; one cylinder per engine cycle
	EXPECT_EQ(LpgCylinderMode::Lpg, lpg.getCylinderMode(0));
	EXPECT_EQ(LpgCylinderMode::Petrol, lpg.getCylinderMode(2));
	EXPECT_EQ(LpgCylinderMode::Petrol, lpg.getCylinderMode(3));
	EXPECT_EQ(LpgCylinderMode::Petrol, lpg.getCylinderMode(1));

	lpg.setRevolutionCounterForUnitTest(2);
	lpgTick(5);
	EXPECT_EQ(LpgCylinderMode::Lpg, lpg.getCylinderMode(2));
	EXPECT_EQ(LpgCylinderMode::Petrol, lpg.getCylinderMode(3));
	EXPECT_EQ(LpgState::Switching, lpg.getState());

	lpg.setRevolutionCounterForUnitTest(4);
	lpgTick(5);
	EXPECT_EQ(LpgCylinderMode::Lpg, lpg.getCylinderMode(3));
	EXPECT_EQ(LpgCylinderMode::Petrol, lpg.getCylinderMode(1));

	lpg.setRevolutionCounterForUnitTest(6);
	lpgTick(5);
	EXPECT_EQ(LpgState::Active, lpg.getState());
	for (size_t cylinder = 0; cylinder < 4; cylinder++) {
		EXPECT_EQ(LpgCylinderMode::Lpg, lpg.getCylinderMode(cylinder));
	}
	EXPECT_TRUE(lpg.lpgValveOpen);
	EXPECT_EQ((uint8_t)LpgState::Active, lpg.lpgState);
}

TEST(LpgStateMachine, CoolantConditionUsesHysteresis) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	config->lpgSwitchMinRpm = 3000;
	lpgTestRunEngine(2000);

	Sensor::setMockValue(SensorType::Clt, 36);
	lpgTick(10);
	// warm, but blocked by the RPM window
	EXPECT_EQ((uint8_t)LpgWaitReason::Rpm, lpg.lpgWaitReason);
	// thermostat opening drops CLT slightly: still within hysteresis
	Sensor::setMockValue(SensorType::Clt, 31);
	lpgTick(10);
	EXPECT_EQ((uint8_t)LpgWaitReason::Rpm, lpg.lpgWaitReason);
	Sensor::setMockValue(SensorType::Clt, 29);
	lpgTick(10);
	EXPECT_EQ((uint8_t)LpgWaitReason::CoolantTemp, lpg.lpgWaitReason);
}

TEST(LpgStateMachine, FuelOverlapInjectsBothFuelsOnFreshCylinder) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	config->lpgOverlapCycles = 2;
	lpgTestRunEngine(2000);
	lpg.setRevolutionCounterForUnitTest(0);
	lpgTick(10);
	lpgTick(600);
	ASSERT_EQ(LpgState::Switching, lpg.getState());
	EXPECT_EQ(LpgCylinderMode::Overlap, lpg.getCylinderMode(0));

	lpg.setRevolutionCounterForUnitTest(4);
	lpgTick(5);
	EXPECT_EQ(LpgCylinderMode::Lpg, lpg.getCylinderMode(0));
	EXPECT_EQ(LpgCylinderMode::Overlap, lpg.getCylinderMode(2));
	EXPECT_EQ(LpgCylinderMode::Overlap, lpg.getCylinderMode(3));
	EXPECT_EQ(LpgCylinderMode::Petrol, lpg.getCylinderMode(1));
}

TEST(LpgStateMachine, LowPressureFallbackLatchesUntilButtonPress) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	setDeltaP(120);
	bringLpgToActive();

	setDeltaP(20);
	lpgTick(1);
	lpgTick(900);
	EXPECT_EQ(LpgState::Active, lpg.getState());
	lpgTick(200);
	ASSERT_EQ(LpgState::EmergencyFallback, lpg.getState());
	EXPECT_EQ(LpgFault::LowPressure, lpg.getFault());
	EXPECT_FALSE(lpg.lpgValveOpen);
	EXPECT_FALSE(lpg.isLpgInjectionActive());
	EXPECT_TRUE(lpg.lpgBuzzerOn);

	// gas returns: no oscillation back to LPG
	setDeltaP(120);
	for (int i = 0; i < 100; i++) {
		lpgTick(50);
		EXPECT_EQ(LpgState::EmergencyFallback, lpg.getState());
		EXPECT_FALSE(lpg.lpgValveOpen);
	}

	// the driver acknowledges with the button and LPG is tried again
	pressButton(100);
	EXPECT_NE(LpgState::EmergencyFallback, lpg.getState());
	EXPECT_EQ(LpgFault::None, lpg.getFault());
	EXPECT_TRUE(lpg.isDriverRequestingLpg());
	lpgTick(10);
	EXPECT_EQ(LpgState::ValvePriming, lpg.getState());
}

TEST(LpgStateMachine, OverpressureFallback) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	setDeltaP(120);
	bringLpgToActive();

	setDeltaP(300);
	lpgTick(1);
	lpgTick(1100);
	EXPECT_EQ(LpgState::EmergencyFallback, lpg.getState());
	EXPECT_EQ(LpgFault::HighPressure, lpg.getFault());
	EXPECT_FALSE(lpg.lpgValveOpen);
}

TEST(LpgStateMachine, PressureSensorFaultFallback) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	setDeltaP(120);
	bringLpgToActive();

	Sensor::setInvalidMockValue(SensorType::LpgPressure);
	lpgTick(1);
	lpgTick(400);
	EXPECT_EQ(LpgState::Active, lpg.getState());
	EXPECT_FALSE(lpg.lpgPressureSensorFault);
	lpgTick(200);
	EXPECT_TRUE(lpg.lpgPressureSensorFault);
	EXPECT_EQ(LpgState::EmergencyFallback, lpg.getState());
	EXPECT_EQ(LpgFault::PressureSensor, lpg.getFault());
}

TEST(LpgStateMachine, ColdGasAndReducerFallback) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	Sensor::setMockValue(SensorType::LpgReducerTemperature, 60);
	bringLpgToActive();

	Sensor::setMockValue(SensorType::LpgReducerTemperature, 5);
	lpgTick(1);
	lpgTick(1100);
	EXPECT_EQ(LpgState::EmergencyFallback, lpg.getState());
	EXPECT_EQ(LpgFault::ReducerTempLow, lpg.getFault());
}

TEST(LpgStateMachine, EngineStopClosesValveWithoutLatching) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	ASSERT_TRUE(lpg.lpgValveOpen);

	lpgTestRunEngine(0);
	lpgTick(1);
	EXPECT_FALSE(lpg.lpgValveOpen);
	EXPECT_FALSE(lpg.isLpgInjectionActive());
	EXPECT_EQ(LpgState::WaitConditions, lpg.getState());
	EXPECT_EQ((uint8_t)LpgWaitReason::EngineStopped, lpg.lpgWaitReason);
	EXPECT_EQ(LpgFault::None, lpg.getFault());

	// restarting needs a fresh priming cycle
	lpgTestRunEngine(2000);
	lpgTick(10);
	EXPECT_EQ(LpgState::ValvePriming, lpg.getState());
}

TEST(LpgStateMachine, SyncLossClosesValveImmediately) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();

	engine->triggerCentral.triggerState.setShaftSynchronized(false);
	lpgTick(1);
	EXPECT_FALSE(lpg.lpgValveOpen);
	EXPECT_FALSE(lpg.isLpgInjectionActive());
}

TEST(LpgStateMachine, ValveOutputPinFollowsState) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	enginePins.lpgValve.init();
	activeConfiguration = *engineConfiguration;

	lpgTick(10);
	EXPECT_FALSE(efiReadPin(Gpio::D10));

	lpgTestRunEngine(2000);
	lpgTick(10);
	ASSERT_EQ(LpgState::ValvePriming, lpg.getState());
	EXPECT_TRUE(efiReadPin(Gpio::D10));

	lpgTestRunEngine(0);
	lpgTick(1);
	EXPECT_FALSE(efiReadPin(Gpio::D10));
}

TEST(LpgStateMachine, TankValveOpensBeforeReducerValve) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	engineConfiguration->lpgTankValvePin = Gpio::D11;
	config->lpgTankValveLead = 200;
	lpgTestRunEngine(2000);

	lpgTick(10);
	ASSERT_EQ(LpgState::ValvePriming, lpg.getState());
	EXPECT_TRUE(lpg.lpgTankValveOpen);
	EXPECT_FALSE(lpg.lpgValveOpen);
	lpgTick(210);
	EXPECT_TRUE(lpg.lpgTankValveOpen);
	EXPECT_TRUE(lpg.lpgValveOpen);
	// priming lasts lead + priming duration
	lpgTick(350);
	EXPECT_EQ(LpgState::ValvePriming, lpg.getState());
	lpgTick(200);
	EXPECT_EQ(LpgState::Switching, lpg.getState());
}

TEST(LpgButtonControl, ShortPressTogglesRequestOncePerPress) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	config->lpgStartupMode = lpg_startup_mode_e::AlwaysPetrol;
	lpg.onIgnitionStateChanged(true);
	lpgTestRunEngine(2000);
	lpgTick(10);
	EXPECT_FALSE(lpg.isDriverRequestingLpg());
	EXPECT_EQ(LpgState::Off, lpg.getState());

	// a long hold while running produces a single toggle on release
	pressButton(3000);
	EXPECT_TRUE(lpg.isDriverRequestingLpg());
	lpgTick(10);
	EXPECT_EQ(LpgState::ValvePriming, lpg.getState());

	pressButton(100);
	EXPECT_FALSE(lpg.isDriverRequestingLpg());
	EXPECT_EQ(LpgState::Off, lpg.getState());
	EXPECT_FALSE(lpg.lpgValveOpen);
}

TEST(LpgButtonControl, StartupModeSelectsInitialRequest) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();

	config->lpgStartupMode = lpg_startup_mode_e::AlwaysLpg;
	lpg.onIgnitionStateChanged(true);
	EXPECT_TRUE(lpg.isDriverRequestingLpg());

	config->lpgStartupMode = lpg_startup_mode_e::AlwaysPetrol;
	lpg.onIgnitionStateChanged(true);
	EXPECT_FALSE(lpg.isDriverRequestingLpg());
}

TEST(LpgButtonControl, EmergencyStartRunsOnLpgWithColdReducer) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	config->lpgStartupMode = lpg_startup_mode_e::AlwaysPetrol;
	lpg.onIgnitionStateChanged(true);
	Sensor::setMockValue(SensorType::Clt, 0);
	Sensor::setMockValue(SensorType::LpgReducerTemperature, 0);
	Sensor::setMockValue(SensorType::LpgGasTemperature, -20);
	setDeltaP(120);

	// ignition on, engine stopped, button held for the emergency hold time
	setMockState(engineConfiguration->lpgSwitchPin, true);
	for (int elapsed = 0; elapsed < 4800; elapsed += 50) {
		lpgTick(50);
	}
	EXPECT_EQ(LpgState::Off, lpg.getState());
	for (int elapsed = 0; elapsed < 400; elapsed += 50) {
		lpgTick(50);
	}
	ASSERT_EQ(LpgState::EmergencyStart, lpg.getState());
	EXPECT_TRUE(lpg.lpgEmergencyStart);
	// one priming shot with the engine stopped
	EXPECT_TRUE(lpg.lpgValveOpen);
	setMockState(engineConfiguration->lpgSwitchPin, false);
	lpgTick(700);
	EXPECT_FALSE(lpg.lpgValveOpen);
	EXPECT_EQ(LpgState::EmergencyStart, lpg.getState());

	// cranking: gas valve open, every cylinder on LPG
	const float crankingRpm = engineConfiguration->cranking.rpm / 2.0f;
	lpgTestRunEngine(crankingRpm);
	lpgTick(5);
	EXPECT_TRUE(lpg.lpgValveOpen);
	EXPECT_TRUE(lpg.isLpgInjectionActive());
	EXPECT_EQ(LpgCylinderMode::Lpg, lpg.getCylinderMode(0));

	// running: active on LPG despite cold reducer and gas
	lpgTestRunEngine(engineConfiguration->cranking.rpm + 500);
	lpgTick(5);
	EXPECT_EQ(LpgState::Active, lpg.getState());
	for (int i = 0; i < 40; i++) {
		lpgTick(50);
	}
	EXPECT_EQ(LpgState::Active, lpg.getState());

	// pressure protection stays active
	setDeltaP(10);
	lpgTick(1);
	lpgTick(1100);
	EXPECT_EQ(LpgState::EmergencyFallback, lpg.getState());
	EXPECT_EQ(LpgFault::LowPressure, lpg.getFault());
}

TEST(LpgCompatibility, DisabledLpgNeverDrivesOutputs) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	engineConfiguration->lpgEnabled = false;
	lpgTestRunEngine(2000);

	for (int i = 0; i < 100; i++) {
		lpgTick(20);
		EXPECT_EQ(LpgState::Off, lpg.getState());
		EXPECT_FALSE(lpg.lpgValveOpen);
		EXPECT_FALSE(lpg.lpgTankValveOpen);
		EXPECT_FALSE(lpg.lpgLedOn);
		EXPECT_FALSE(lpg.isLpgInjectionActive());
	}
	EXPECT_EQ((uint8_t)LpgWaitReason::Disabled, lpg.lpgWaitReason);
	EXPECT_TRUE(lpg.allowPetrolLtftLearning());
	EXPECT_FLOAT_EQ(12.5f, lpg.getBaseIgnitionAdvance(12.5f, 2000, 50));
	EXPECT_FLOAT_EQ(0.95f, lpg.getTargetLambda(0.95f, 2000, 50));
}

static constexpr uint8_t COND_NOT_MET = (uint8_t)LpgConditionStatus::NotMet;
static constexpr uint8_t COND_MET = (uint8_t)LpgConditionStatus::Met;
static constexpr uint8_t COND_NOT_CHECKED = (uint8_t)LpgConditionStatus::NotChecked;

TEST(LpgSwitchConditions, StatusOfEveryConditionIsPublished) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	config->lpgSwitchOnlyBelowTps = true;
	config->lpgSwitchMaxTps = 5;
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 30);
	Sensor::setMockValue(SensorType::Clt, 20);
	Sensor::setMockValue(SensorType::Map, 95);
	lpgTestRunEngine(4500);
	lpgTick(10);

	EXPECT_EQ(LpgState::WaitConditions, lpg.getState());
	EXPECT_EQ(COND_MET, lpg.lpgCondOutputs);
	EXPECT_EQ(COND_MET, lpg.lpgCondSensors);
	EXPECT_EQ(COND_MET, lpg.lpgCondRunning);
	// delays are 0 and there is no reducer sensor
	EXPECT_EQ(COND_NOT_CHECKED, lpg.lpgCondStartDelay);
	EXPECT_EQ(COND_NOT_CHECKED, lpg.lpgCondReducerTemp);
	EXPECT_EQ(COND_NOT_MET, lpg.lpgCondCoolantTemp);
	EXPECT_EQ(COND_MET, lpg.lpgCondMinRpm);
	EXPECT_EQ(COND_NOT_MET, lpg.lpgCondMaxRpm);
	EXPECT_EQ(COND_NOT_MET, lpg.lpgCondMap);
	EXPECT_EQ(COND_NOT_MET, lpg.lpgCondTps);
	// the first failing condition is the wait reason
	EXPECT_EQ((uint8_t)LpgWaitReason::CoolantTemp, lpg.lpgWaitReason);

	Sensor::setMockValue(SensorType::Clt, 90);
	lpgTick(10);
	EXPECT_EQ(COND_MET, lpg.lpgCondCoolantTemp);
	EXPECT_EQ((uint8_t)LpgWaitReason::Rpm, lpg.lpgWaitReason);

	lpgTestRunEngine(2000);
	lpgTick(10);
	EXPECT_EQ(COND_MET, lpg.lpgCondMaxRpm);
	EXPECT_EQ((uint8_t)LpgWaitReason::Map, lpg.lpgWaitReason);

	Sensor::setMockValue(SensorType::Map, 40);
	lpgTick(10);
	EXPECT_EQ(COND_MET, lpg.lpgCondMap);
	EXPECT_EQ((uint8_t)LpgWaitReason::Tps, lpg.lpgWaitReason);
	EXPECT_EQ(LpgState::WaitConditions, lpg.getState());

	Sensor::setMockValue(SensorType::DriverThrottleIntent, 2);
	lpgTick(10);
	EXPECT_EQ(COND_MET, lpg.lpgCondTps);
	EXPECT_EQ(LpgState::ValvePriming, lpg.getState());
	EXPECT_TRUE(lpg.lpgConditionsMet);
}

TEST(LpgSwitchConditions, ZeroThresholdsAreNotChecked) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	config->lpgMinCoolantTemp = 0;
	config->lpgSwitchMinRpm = 0;
	config->lpgSwitchMaxRpm = 0;
	config->lpgSwitchMaxMap = 0;
	config->lpgSwitchOnlyBelowTps = true;
	config->lpgSwitchMaxTps = 0;
	// values that every enabled threshold above would reject
	Sensor::setMockValue(SensorType::Clt, -20);
	Sensor::setMockValue(SensorType::Map, 250);
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 90);
	lpgTestRunEngine(7000);
	lpgTick(10);

	EXPECT_EQ(COND_NOT_CHECKED, lpg.lpgCondCoolantTemp);
	EXPECT_EQ(COND_NOT_CHECKED, lpg.lpgCondMinRpm);
	EXPECT_EQ(COND_NOT_CHECKED, lpg.lpgCondMaxRpm);
	EXPECT_EQ(COND_NOT_CHECKED, lpg.lpgCondMap);
	EXPECT_EQ(COND_NOT_CHECKED, lpg.lpgCondTps);
	EXPECT_EQ((uint8_t)LpgWaitReason::None, lpg.lpgWaitReason);
	EXPECT_EQ(LpgState::ValvePriming, lpg.getState());
}

TEST(LpgSwitchConditions, ZeroReducerThresholdIsNotChecked) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	config->lpgMinReducerTemp = 30;
	config->lpgMinReducerTempSafety = -40;
	Sensor::setMockValue(SensorType::LpgReducerTemperature, 10);
	lpgTestRunEngine(2000);
	lpgTick(10);
	EXPECT_EQ(COND_NOT_MET, lpg.lpgCondReducerTemp);
	EXPECT_EQ((uint8_t)LpgWaitReason::ReducerTemp, lpg.lpgWaitReason);

	config->lpgMinReducerTemp = 0;
	lpgTick(10);
	EXPECT_EQ(COND_NOT_CHECKED, lpg.lpgCondReducerTemp);
	EXPECT_EQ(LpgState::ValvePriming, lpg.getState());
}

TEST(LpgSwitchConditions, ZeroWarmStartTemperatureKeepsTheNormalDelay) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	config->lpgSwitchDelayAfterStart = 10;
	config->lpgWarmStartDelay = 0;
	config->lpgWarmStartCoolantTemp = 0;
	lpgTestRunEngine(2000);
	lpgTick(10);
	EXPECT_EQ(COND_NOT_MET, lpg.lpgCondStartDelay);
	EXPECT_EQ((uint8_t)LpgWaitReason::StartDelay, lpg.lpgWaitReason);

	lpgTick(10000);
	EXPECT_EQ(COND_MET, lpg.lpgCondStartDelay);
	EXPECT_EQ(LpgState::ValvePriming, lpg.getState());
}

TEST(LpgDebugCylinderFuel, SelectedCylinderStaysOnPetrol) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	EXPECT_FALSE(lpg.lpgDebugCylinderPetrol);
	EXPECT_EQ(4, lpg.lpgSwitchedCylinders);

	config->lpgDebugCylinderFuel[2] = lpg_cylinder_fuel_e::Petrol;
	lpgTick(5);
	EXPECT_EQ(LpgState::Active, lpg.getState());
	EXPECT_TRUE(lpg.lpgDebugCylinderPetrol);
	EXPECT_EQ(3, lpg.lpgSwitchedCylinders);
	EXPECT_EQ(LpgCylinderMode::Petrol, lpg.getCylinderMode(2));
	EXPECT_EQ(LpgCylinderMode::Lpg, lpg.getCylinderMode(0));
	EXPECT_EQ(LpgCylinderMode::Lpg, lpg.getCylinderMode(1));
	EXPECT_EQ(LpgCylinderMode::Lpg, lpg.getCylinderMode(3));
	EXPECT_TRUE(lpg.lpgValveOpen);

	config->lpgDebugCylinderFuel[2] = lpg_cylinder_fuel_e::Lpg;
	lpgTick(5);
	EXPECT_EQ(LpgCylinderMode::Lpg, lpg.getCylinderMode(2));
	EXPECT_FALSE(lpg.lpgDebugCylinderPetrol);
}

TEST(LpgDebugCylinderFuel, ClearedAtIgnitionOffAndPowerUp) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	config->lpgDebugCylinderFuel[1] = lpg_cylinder_fuel_e::Petrol;
	lpg.onIgnitionStateChanged(false);
	EXPECT_EQ(lpg_cylinder_fuel_e::Lpg, config->lpgDebugCylinderFuel[1]);

	config->lpgDebugCylinderFuel[3] = lpg_cylinder_fuel_e::Petrol;
	lpg.init();
	EXPECT_EQ(lpg_cylinder_fuel_e::Lpg, config->lpgDebugCylinderFuel[3]);
}
