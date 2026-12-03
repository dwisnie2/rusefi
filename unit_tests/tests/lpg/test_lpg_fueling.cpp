#include "pch.h"

#include "lpg_test_util.h"
#include "fuel_math.h"
#include "advance_map.h"
#include "dfco.h"
#include "main_trigger_callback.h"
#include "bench_test.h"

using ::testing::_;
using ::testing::Return;
using ::testing::NiceMock;

static constexpr float PETROL_CYCLE_MASS = 0.040f;

static InjectionMassComponents petrolParts(float cycleMass = PETROL_CYCLE_MASS) {
	InjectionMassComponents parts;
	parts.cycleFuelMass = cycleMass;
	parts.durationMultiplier = 1;
	parts.accelFuelMass = 0;
	parts.isCranking = false;
	return parts;
}

static float runLpgFueling(const InjectionMassComponents& parts, float rpm = 2000, float load = 50) {
	for (size_t cylinder = 0; cylinder < MAX_CYLINDER_COUNT; cylinder++) {
		engine->engineState.injectionMass[cylinder] = parts.cycleFuelMass * parts.durationMultiplier;
	}
	ClosedLoopFuelResult stft;
	return getLpg().updateFueling(rpm, load, parts, 1, 0, stft);
}

TEST(LpgFueling, DoseUsesLpgStoichiometricRatio) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	engine->fuelComputer.stoichiometricRatio = 14.7f;
	config->lpgStoichRatio = 15.5f;

	EXPECT_FLOAT_EQ(0, runLpgFueling(petrolParts()));
	for (size_t cylinder = 0; cylinder < 4; cylinder++) {
		EXPECT_NEAR(PETROL_CYCLE_MASS * 14.7f / 15.5f, lpg.getCylinderLpgMass(cylinder), 1e-6) << cylinder;
		// petrol injectors are off on LPG
		EXPECT_FLOAT_EQ(0, engine->engineState.injectionMass[cylinder]) << cylinder;
	}
	EXPECT_NEAR(14.7f / 15.5f, (float)lpg.lpgMassRatio, 1e-3);
	EXPECT_NEAR(1.0f, lpg.getLpgFuelFraction(), 1e-6);

	// flex fuel changes the petrol stoich only, the LPG dose follows the same air mass
	engine->fuelComputer.stoichiometricRatio = 9.0f;
	runLpgFueling(petrolParts(PETROL_CYCLE_MASS * 14.7f / 9.0f));
	EXPECT_NEAR(PETROL_CYCLE_MASS * 14.7f / 15.5f, lpg.getCylinderLpgMass(0), 1e-6);
}

TEST(LpgFueling, IsolatedFromPetrolInjectorModelAndInjectionMode) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	engine->fuelComputer.stoichiometricRatio = 14.7f;

	runLpgFueling(petrolParts());
	const float lpgMass = lpg.getCylinderLpgMass(0);
	const float lpgDuration = lpg.getLpgInjectionDuration(lpgMass);
	ASSERT_GT(lpgDuration, 0);

	// petrol rail pressure compensation, flow and dead time do not touch the LPG pulse
	engineConfiguration->injector.flow = 999;
	engineConfiguration->injectorCompensationMode = ICM_FixedRailPressure;
	engineConfiguration->fuelReferencePressure = 500;
	setTable(engineConfiguration->injector.battLagCorrTable, 5.0f);
	engine->module<InjectorModelPrimary>()->prepare();
	runLpgFueling(petrolParts());
	EXPECT_FLOAT_EQ(lpgMass, lpg.getCylinderLpgMass(0));
	EXPECT_FLOAT_EQ(lpgDuration, lpg.getLpgInjectionDuration(lpg.getCylinderLpgMass(0)));

	// batch petrol pulses carry half the cycle mass, LPG still gets one full sequential pulse
	auto batch = petrolParts();
	batch.durationMultiplier = 0.5f;
	runLpgFueling(batch);
	EXPECT_FLOAT_EQ(lpgMass, lpg.getCylinderLpgMass(0));
}

TEST(LpgFueling, AccelerationEnrichmentAndCrankingMultipliers) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	config->lpgStoichRatio = 15.5f;
	config->lpgAeMultiplier = 0.5f;
	config->lpgCrankingMultiplier = 1.5f;

	auto parts = petrolParts();
	parts.accelFuelMass = 0.010f;
	runLpgFueling(parts);
	EXPECT_NEAR(PETROL_CYCLE_MASS + 0.005f, lpg.getCylinderLpgMass(0), 1e-6);

	auto cranking = petrolParts();
	cranking.isCranking = true;
	runLpgFueling(cranking);
	EXPECT_NEAR(PETROL_CYCLE_MASS * 1.5f, lpg.getCylinderLpgMass(0), 1e-6);
}

TEST(LpgFueling, AlternativeVeTableScalesLpgOnly) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	config->lpgStoichRatio = 15.5f;

	engine->engineState.currentVe = 80;
	engine->engineState.veTableYAxis = 50;
	setTable(config->lpgVeTable, 88.0f);
	config->lpgUseVeTable = true;
	runLpgFueling(petrolParts());
	EXPECT_NEAR(PETROL_CYCLE_MASS * 1.1f, lpg.getCylinderLpgMass(0), 1e-5);

	config->lpgUseVeTable = false;
	runLpgFueling(petrolParts());
	EXPECT_NEAR(PETROL_CYCLE_MASS, lpg.getCylinderLpgMass(0), 1e-6);
}

TEST(LpgFueling, CylinderTrimsAreIndependent) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	config->lpgStoichRatio = 15.5f;
	config->lpgCylinderTrim[2] = 10;

	runLpgFueling(petrolParts());
	EXPECT_NEAR(PETROL_CYCLE_MASS, lpg.getCylinderLpgMass(0), 1e-6);
	EXPECT_NEAR(PETROL_CYCLE_MASS * 1.1f, lpg.getCylinderLpgMass(2), 1e-6);
}

TEST(LpgFueling, PetrolShareAndMinimumPetrolBlendPulse) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	config->lpgStoichRatio = 15.5f;
	config->lpgUsePetrolShareTable = true;
	setTable(config->lpgPetrolShareTable, 20.0f);
	config->lpgMinPetrolBlendPw = 1.5f;

	NiceMock<MockInjectorModel2> petrolInjector;
	engine->module<InjectorModelPrimary>().set(&petrolInjector);

	// the petrol share would be a 1.0 ms pulse: too short, that cycle runs fully on LPG
	EXPECT_CALL(petrolInjector, getInjectionDuration(_)).WillRepeatedly(Return(1.0f));
	EXPECT_FLOAT_EQ(0, runLpgFueling(petrolParts()));
	EXPECT_FLOAT_EQ(0, engine->engineState.injectionMass[0]);
	EXPECT_NEAR(PETROL_CYCLE_MASS, lpg.getCylinderLpgMass(0), 1e-6);
	EXPECT_FALSE(lpg.lpgBlending);

	// a 3 ms petrol pulse is fine: both fuels in the same cycle
	EXPECT_CALL(petrolInjector, getInjectionDuration(_)).WillRepeatedly(Return(3.0f));
	EXPECT_NEAR(0.2f, runLpgFueling(petrolParts()), 1e-3);
	EXPECT_NEAR(PETROL_CYCLE_MASS * 0.2f, engine->engineState.injectionMass[0], 1e-5);
	EXPECT_NEAR(PETROL_CYCLE_MASS * 0.8f, lpg.getCylinderLpgMass(0), 1e-5);
	EXPECT_TRUE(lpg.lpgBlending);
	EXPECT_NEAR(0.8f, lpg.getLpgFuelFraction(), 1e-3);
}

TEST(LpgFueling, DutyCycleLimitAddsPetrol) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	config->lpgStoichRatio = 15.5f;
	config->lpgMaxDutyCycle = 50;
	config->lpgDutyCycleAction = lpg_dc_action_e::AddPetrol;
	config->lpgMinPetrolBlendPw = 0;

	// 2000 rpm: 60 ms per cycle; 200 mg at 2.5 g/s is 80 ms -> way above 50 %
	runLpgFueling(petrolParts(0.200f));
	EXPECT_TRUE(lpg.lpgDutyCycleLimited);
	EXPECT_GT(engine->engineState.injectionMass[0], 0);
	EXPECT_LT(lpg.getCylinderLpgMass(0), 0.200f);
}

TEST(LpgFueling, DutyCycleFallbackLatches) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	config->lpgStoichRatio = 15.5f;
	config->lpgMaxDutyCycle = 50;
	config->lpgDutyCycleAction = lpg_dc_action_e::FallbackToPetrol;

	runLpgFueling(petrolParts(0.200f));
	lpgTick(1);
	lpgTick(1100);
	EXPECT_EQ(LpgState::EmergencyFallback, lpg.getState());
	EXPECT_EQ(LpgFault::DutyCycle, lpg.getFault());
}

TEST(LpgFueling, SwitchingSplitsPetrolAndLpgPerCylinder) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	lpgTestRunEngine(2000);
	lpg.setRevolutionCounterForUnitTest(0);
	lpgTick(10);
	lpgTick(600);
	ASSERT_EQ(LpgState::Switching, lpg.getState());
	lpg.setRevolutionCounterForUnitTest(2);
	lpgTick(5);
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	config->lpgStoichRatio = 15.5f;

	EXPECT_FLOAT_EQ(1, runLpgFueling(petrolParts()));
	// cylinders 0 and 2 switched, 3 and 1 still on petrol
	EXPECT_FLOAT_EQ(0, engine->engineState.injectionMass[0]);
	EXPECT_FLOAT_EQ(0, engine->engineState.injectionMass[2]);
	EXPECT_FLOAT_EQ(PETROL_CYCLE_MASS, engine->engineState.injectionMass[3]);
	EXPECT_FLOAT_EQ(PETROL_CYCLE_MASS, engine->engineState.injectionMass[1]);
	EXPECT_GT(lpg.getCylinderLpgMass(0), 0);
	EXPECT_FLOAT_EQ(0, lpg.getCylinderLpgMass(3));
	EXPECT_NEAR(0.5f, lpg.getLpgFuelFraction(), 1e-6);
	// the petrol trim bank must not learn from mixed operation
	EXPECT_FALSE(lpg.allowPetrolLtftLearning());
}

TEST(LpgFueling, DisabledLpgLeavesPetrolMassUntouched) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	engineConfiguration->lpgEnabled = false;
	lpgTestRunEngine(2000);
	lpgTick(10);

	EXPECT_FLOAT_EQ(1, runLpgFueling(petrolParts()));
	for (size_t cylinder = 0; cylinder < MAX_CYLINDER_COUNT; cylinder++) {
		EXPECT_FLOAT_EQ(PETROL_CYCLE_MASS, engine->engineState.injectionMass[cylinder]);
		EXPECT_FLOAT_EQ(0, lpg.getCylinderLpgMass(cylinder));
	}
	EXPECT_FLOAT_EQ(0, lpg.getLpgFuelFraction());
}

TEST(LpgFueling, DecelFuelCutAppliesToLpg) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	EXPECT_CALL(*eth.mockAirmass, getAirmass(_, _)).WillRepeatedly(Return(AirmassResult{0.1008f, 50.0f}));
	auto& lpg = getLpg();
	bringLpgToActive();

	engineConfiguration->coastingFuelCutEnabled = true;
	engineConfiguration->coastingFuelCutRpmLow = 1300;
	engineConfiguration->coastingFuelCutRpmHigh = 1500;
	engineConfiguration->coastingFuelCutVssLow = 0;
	engineConfiguration->coastingFuelCutVssHigh = 0;
	engineConfiguration->coastingFuelCutTps = 2;
	engineConfiguration->coastingFuelCutClt = 30;
	engineConfiguration->coastingFuelCutMap = 100;
	engineConfiguration->dfcoDelay = 0;

	Sensor::setMockValue(SensorType::DriverThrottleIntent, 50);
	engine->module<DfcoController>()->update();
	ASSERT_FALSE(engine->module<DfcoController>()->cutFuel());
	InjectionMassComponents parts;
	getInjectionMass(2000, &parts);
	ASSERT_GT(parts.cycleFuelMass, 0);
	ClosedLoopFuelResult stft;
	lpg.updateFueling(2000, 50, parts, 1, 0, stft);
	EXPECT_GT(lpg.getCylinderLpgMass(0), 0);

	Sensor::setMockValue(SensorType::DriverThrottleIntent, 0);
	engine->module<DfcoController>()->update();
	ASSERT_TRUE(engine->module<DfcoController>()->cutFuel());
	getInjectionMass(2000, &parts);
	EXPECT_FLOAT_EQ(0, parts.cycleFuelMass);
	lpg.updateFueling(2000, 50, parts, 1, 0, stft);
	for (size_t cylinder = 0; cylinder < 4; cylinder++) {
		EXPECT_FLOAT_EQ(0, lpg.getCylinderLpgMass(cylinder));
	}
}

static void prepareLpgPulseForCylinderZero() {
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	config->lpgStoichRatio = 15.5f;
	runLpgFueling(petrolParts(0.020f));
	engine->engineState.injectionOffset = 0;
	engine->engineState.injectionDuration = 0;
	engine->engineState.shouldUpdateInjectionTiming = true;
	engineConfiguration->injectionTimingMode = InjectionTimingMode::Start;
	// LPG start angle of cylinder 1 is 100 degrees, away from its petrol start angle (0)
	config->lpgInjectionTimingOffset = 100;
}

TEST(LpgScheduling, LpgPulseDrivesOwnInjectorWithLpgDuration) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	prepareLpgPulseForCylinderZero();

	InjectionEvent event;
	event.setIndex(0);
	ASSERT_TRUE(event.update());
	EXPECT_NEAR(100, event.lpgStartAngle, 1e-3);

	event.onTriggerTooth(getTimeNowNt(), 99, 101);
	ASSERT_EQ(2, engine->scheduler.size());

	auto* open = engine->scheduler.getForUnitTest(0);
	auto* close = engine->scheduler.getForUnitTest(1);
	const float expectedMs = lpg.getLpgInjectionDuration(lpg.getCylinderLpgMass(0));
	EXPECT_NEAR(expectedMs * 1000, NT2US(close->getMomentNt() - open->getMomentNt()), 2);

	auto openAction = open->action;
	auto closeAction = close->action;
	openAction.execute();
	EXPECT_EQ(1, enginePins.injectorsLpg[0].getOverlappingCounter());
	EXPECT_EQ(0, enginePins.injectors[0].getOverlappingCounter());
	closeAction.execute();
	EXPECT_EQ(0, enginePins.injectorsLpg[0].getOverlappingCounter());
}

TEST(LpgScheduling, NoLpgPulseOnPetrol) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureLpgForTest();
	config->lpgStartupMode = lpg_startup_mode_e::AlwaysPetrol;
	getLpg().onIgnitionStateChanged(true);
	lpgTestRunEngine(2000);
	lpgTick(10);
	prepareLpgPulseForCylinderZero();

	InjectionEvent event;
	event.setIndex(0);
	ASSERT_TRUE(event.update());
	event.onTriggerTooth(getTimeNowNt(), 99, 101);
	EXPECT_EQ(0, engine->scheduler.size());
}

TEST(LpgScheduling, RevLimiterCutsLpgInjection) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	EXPECT_CALL(*eth.mockAirmass, getAirmass(_, _)).WillRepeatedly(Return(AirmassResult{0.1008f, 50.0f}));
	bringLpgToActive();
	engine->periodicFastCallback();
	ASSERT_GT(getLpg().getCylinderLpgMass(0), 0);
	getFuelSchedule()->invalidate();

	engineConfiguration->rpmHardLimit = 1500;
	engineConfiguration->cutFuelOnHardLimit = true;
	getLimpManager()->updateState(2000, getTimeNowNt());
	ASSERT_FALSE(getLimpManager()->allowInjection());

	auto before = engine->engineState.fuelInjectionCounter;
	mainTriggerCallback(1, getTimeNowNt(), 0, 719);
	eth.moveTimeForwardAndInvokeEventsUs(100'000);
	EXPECT_EQ(before, engine->engineState.fuelInjectionCounter);
	EXPECT_EQ(0, enginePins.injectorsLpg[0].getOverlappingCounter());

	engineConfiguration->rpmHardLimit = 7000;
	getLimpManager()->updateState(2000, getTimeNowNt());
	ASSERT_TRUE(getLimpManager()->allowInjection());
	ASSERT_GT(getLpg().getCylinderLpgMass(0), 0);
	mainTriggerCallback(1, getTimeNowNt(), 0, 719);
	eth.moveTimeForwardAndInvokeEventsUs(100'000);
	EXPECT_GT(engine->engineState.fuelInjectionCounter, before);
	EXPECT_EQ(0, enginePins.injectorsLpg[0].getOverlappingCounter());
}

TEST(LpgIgnition, LpgTableReplacesBaseAdvanceAndBlends) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	configureLpgForTest();
	engineConfiguration->useSeparateAdvanceForIdle = false;
	setTable(config->ignitionTable, 20.0f);
	setTable(config->lpgIgnitionTable, 30.0f);
	config->lpgUseIgnitionTable = true;
	lpgTestRunEngine(2000);

	const float petrolAdvance = getRunningAdvance(2000, 50);

	// half of the cylinders switched: half way between the tables
	lpg.setRevolutionCounterForUnitTest(0);
	lpgTick(10);
	lpgTick(600);
	lpg.setRevolutionCounterForUnitTest(2);
	lpgTick(5);
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	runLpgFueling(petrolParts());
	ASSERT_NEAR(0.5f, lpg.getLpgFuelFraction(), 1e-6);
	EXPECT_NEAR(petrolAdvance + 5, getRunningAdvance(2000, 50), 1e-3);

	lpg.setRevolutionCounterForUnitTest(100);
	lpgTick(5);
	ASSERT_EQ(LpgState::Active, lpg.getState());
	runLpgFueling(petrolParts());
	const float lpgAdvance = getRunningAdvance(2000, 50);
	EXPECT_NEAR(petrolAdvance + 10, lpgAdvance, 1e-3);
	// CLT / IAT / idle timing corrections are added on top of whichever base table is used
	const float lpgCorrections = engine->ignitionState.getWrappedAdvance(2000, 50) - lpgAdvance;

	// switched off table: back to petrol advance, same corrections
	config->lpgUseIgnitionTable = false;
	EXPECT_NEAR(petrolAdvance, getRunningAdvance(2000, 50), 1e-3);
	EXPECT_NEAR(lpgCorrections, engine->ignitionState.getWrappedAdvance(2000, 50) - getRunningAdvance(2000, 50), 1e-3);
}

TEST(LpgIgnition, KnockRetardActsOnLpgTiming) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	engineConfiguration->useSeparateAdvanceForIdle = false;
	setTable(config->ignitionTable, 20.0f);
	setTable(config->lpgIgnitionTable, 30.0f);
	config->lpgUseIgnitionTable = true;
	bringLpgToActive();
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	runLpgFueling(petrolParts());
	ASSERT_NEAR(1.0f, lpg.getLpgFuelFraction(), 1e-6);

	engineConfiguration->knockRetardAggression = 10;
	engineConfiguration->knockSuppressMinTps = 0;
	setArrayValues(config->knockBaseNoise, -50);
	setTable(config->maxKnockRetardTable, 15);
	auto& knock = engine->module<KnockController>().unmock();
	knock.onFastCallback();

	const float lpgTiming = getRunningAdvance(2000, 50);
	engine->engineState.timingAdvance[0] = lpgTiming;
	knock.onKnockSenseCompleted(0, 30, 0);
	// 10 % of the distance from the LPG timing to -20 degrees
	EXPECT_NEAR(0.1f * (lpgTiming + 20), knock.getKnockRetard(), 1e-3);
}

TEST(LpgLambda, TargetLambdaBlendsTowardsLpgTable) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	setTable(config->lambdaTable, 1.0f);
	setTable(config->lpgLambdaTable, 0.9f);
	config->lpgUseLambdaTable = true;
	bringLpgToActive();

	const float lpgLambda = config->lpgLambdaTable[0][0];
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	runLpgFueling(petrolParts());
	ASSERT_NEAR(1.0f, lpg.getLpgFuelFraction(), 1e-6);
	EXPECT_NEAR(lpgLambda, engine->fuelComputer.getTargetLambda(2000, 50), 1e-3);

	config->lpgUseLambdaTable = false;
	EXPECT_NEAR(1.0f, engine->fuelComputer.getTargetLambda(2000, 50), 1e-3);
}

TEST(LpgLtft, LearnsOnlyOnPureLpgAndTrimsLpgDose) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	config->lpgStoichRatio = 15.5f;
	config->lpgLtftEnabled = true;
	engineConfiguration->ltft.deadband = 0;
	engineConfiguration->ltft.maxAdd = 25;
	engineConfiguration->ltft.maxRemove = 25;
	setArrayValues(engineConfiguration->ltft.timeConstant, 1);
	engine->module<ShortTermFuelTrim>()->stftCorrectionState = stftEnabled;

	const float load = config->veLoadBins[5];
	const float rpm = config->veRpmBins[5];
	ClosedLoopFuelResult rich;
	rich.banks[0] = 1.1f;
	rich.banks[1] = 1.1f;
	for (int i = 0; i < 2000; i++) {
		getLpg().updateFueling(rpm, load, petrolParts(), 1, 0, rich);
	}
	EXPECT_NEAR(0.1f, lpg.getLtft().getTrim(0, 5, 5), 0.01f);
	EXPECT_FALSE(lpg.allowPetrolLtftLearning());

	// learned trim multiplies the LPG dose (on top of the STFT); this call learns again afterwards
	const float learnedTrim = lpg.getLtft().getTrim(0, 5, 5);
	ClosedLoopFuelResult neutral;
	getLpg().updateFueling(rpm, load, petrolParts(), 1, 0, neutral);
	EXPECT_NEAR(PETROL_CYCLE_MASS * (1 + learnedTrim), lpg.getCylinderLpgMass(0), 1e-5);

	lpg.getLtft().reset();
	EXPECT_FLOAT_EQ(0, lpg.getLtft().getTrim(0, 5, 5));
}

TEST(LpgBench, OutputTestsRequireStoppedEngine) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureLpgForTest();

	handleBenchCategory(BENCH_LPG_VALVE);
	EXPECT_EQ(&enginePins.lpgValve, takePendingBenchRequestForUnitTest().pin);
	handleBenchCategory(BENCH_LPG_INJ_3);
	EXPECT_EQ(&enginePins.injectorsLpg[2], takePendingBenchRequestForUnitTest().pin);

	lpgTestRunEngine(2000);
	handleBenchCategory(BENCH_LPG_INJ_1);
	EXPECT_EQ(nullptr, takePendingBenchRequestForUnitTest().pin);
}
