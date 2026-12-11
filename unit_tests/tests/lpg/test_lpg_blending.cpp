#include "pch.h"

#include "lpg_test_util.h"
#include "fuel_math.h"
#include "spark_logic.h"

#include <vector>

using ::testing::_;
using ::testing::Return;
using ::testing::NiceMock;

static constexpr float BLEND_CYCLE_MASS = 0.040f;

static float runBlendFueling(float cycleMass = BLEND_CYCLE_MASS, float rpm = 2000) {
	engine->fuelComputer.stoichiometricRatio = 15.5f;
	config->lpgStoichRatio = 15.5f;
	for (size_t cylinder = 0; cylinder < MAX_CYLINDER_COUNT; cylinder++) {
		engine->engineState.injectionMass[cylinder] = cycleMass;
	}
	InjectionMassComponents parts;
	parts.cycleFuelMass = cycleMass;
	parts.durationMultiplier = 1;
	parts.accelFuelMass = 0;
	parts.isCranking = false;
	ClosedLoopFuelResult stft;
	return getLpg().updateFueling(rpm, 50, parts, 1, 0, stft);
}

// crank only trigger: sequential petrol injection is honoured without waiting for cam sync
static void forceSequentialInjection() {
	engineConfiguration->injectionMode = IM_SEQUENTIAL;
	engine->triggerCentral.triggerState.setNeedsDisambiguation(false, false);
	ASSERT_EQ(IM_SEQUENTIAL, getCurrentInjectionMode());
}

static void forcePetrolShare(uint8_t percent) {
	config->lpgBlendOverrideEnable = true;
	config->lpgBlendOverridePct = percent;
}

static void setGasDeltaP(float deltaP) {
	// absolute gas pressure sensor, engine MAP is 40 kPa in configureLpgForTest()
	Sensor::setMockValue(SensorType::LpgPressure, 40 + deltaP);
}

static void pressLpgButton() {
	setMockState(engineConfiguration->lpgSwitchPin, true);
	for (int i = 0; i < 5; i++) {
		lpgTick(20);
	}
	setMockState(engineConfiguration->lpgSwitchPin, false);
	lpgTick(20);
	lpgTick(60);
}

// petrol decision of every slot in firing order, per engine cycle
static std::vector<std::vector<bool>> runSigmaDelta(size_t cylinders, float share, size_t cycles) {
	LpgSigmaDelta blend;
	blend.reset(cylinders);
	std::vector<std::vector<bool>> result;
	for (size_t cycle = 0; cycle < cycles; cycle++) {
		std::vector<bool> petrol;
		for (size_t slot = 0; slot < cylinders; slot++) {
			petrol.push_back(blend.step(slot, share));
		}
		result.push_back(petrol);
	}
	return result;
}

TEST(LpgBlendMath, SlotPhasesSpreadOverFiringOrder) {
	const float expected4[] = { 0, 0.5f, 0.25f, 0.75f };
	for (size_t slot = 0; slot < 4; slot++) {
		EXPECT_NEAR(expected4[slot], lpgBlendSlotPhase(slot, 4), 1e-6) << slot;
	}
	const float expected6[] = { 0, 0.5f, 1.0f / 6, 4.0f / 6, 2.0f / 6, 5.0f / 6 };
	for (size_t slot = 0; slot < 6; slot++) {
		EXPECT_NEAR(expected6[slot], lpgBlendSlotPhase(slot, 6), 1e-6) << slot;
	}
	// any count: a permutation of k/N
	for (size_t cylinders = 1; cylinders <= 12; cylinders++) {
		std::vector<bool> used(cylinders, false);
		for (size_t slot = 0; slot < cylinders; slot++) {
			const size_t k = (size_t)(lpgBlendSlotPhase(slot, cylinders) * cylinders + 0.5f);
			ASSERT_LT(k, cylinders);
			EXPECT_FALSE(used[k]) << cylinders << " " << slot;
			used[k] = true;
		}
	}
}

TEST(LpgBlendMath, SigmaDeltaLimits) {
	for (size_t cylinders : { 4, 6 }) {
		for (const auto& cycle : runSigmaDelta(cylinders, 0, 10)) {
			for (bool petrol : cycle) {
				EXPECT_FALSE(petrol);
			}
		}
		for (const auto& cycle : runSigmaDelta(cylinders, 1, 10)) {
			for (bool petrol : cycle) {
				EXPECT_TRUE(petrol);
			}
		}
	}
}

TEST(LpgBlendMath, SigmaDeltaExactShareEqualCylindersAndSpread) {
	struct Case {
		size_t cylinders;
		float share;
		// engine cycles in which every cylinder gets exactly one petrol charge
		size_t window;
	};
	const Case cases[] = {
		{ 4, 0.25f, 4 }, { 4, 1.0f / 3, 3 }, { 4, 0.5f, 2 },
		{ 6, 0.25f, 4 }, { 6, 1.0f / 3, 3 }, { 6, 0.5f, 2 },
	};
	for (const auto& c : cases) {
		SCOPED_TRACE(testing::Message() << c.cylinders << " cylinders, share " << c.share);
		const size_t windows = 5;
		const auto petrol = runSigmaDelta(c.cylinders, c.share, c.window * windows);

		for (size_t window = 0; window < windows; window++) {
			size_t total = 0;
			for (size_t slot = 0; slot < c.cylinders; slot++) {
				size_t perCylinder = 0;
				for (size_t cycle = window * c.window; cycle < (window + 1) * c.window; cycle++) {
					perCylinder += petrol[cycle][slot] ? 1 : 0;
				}
				EXPECT_EQ(1u, perCylinder) << "window " << window << " slot " << slot;
				total += perCylinder;
			}
			EXPECT_EQ(c.cylinders, total) << "window " << window;
		}

		for (size_t cycle = 0; cycle < petrol.size(); cycle++) {
			size_t petrolInCycle = 0;
			for (size_t slot = 0; slot < c.cylinders; slot++) {
				petrolInCycle += petrol[cycle][slot] ? 1 : 0;
				// never two neighbours in firing order on petrol in one cycle
				if (slot + 1 < c.cylinders) {
					EXPECT_FALSE(petrol[cycle][slot] && petrol[cycle][slot + 1]) << "cycle " << cycle << " slot " << slot;
				}
			}
			EXPECT_LT(petrolInCycle, c.cylinders) << "cycle " << cycle;
			EXPECT_GE(petrolInCycle, 1u) << "cycle " << cycle;
			if (c.share == 0.5f) {
				// 50%: petrol and LPG strictly alternate along the firing order
				for (size_t slot = 0; slot + 1 < c.cylinders; slot++) {
					EXPECT_NE(petrol[cycle][slot], petrol[cycle][slot + 1]) << "cycle " << cycle << " slot " << slot;
				}
			}
		}
	}
}

TEST(LpgBlendMath, SigmaDeltaQuarterShareRotatesOneCylinderPerCycle) {
	const auto petrol = runSigmaDelta(4, 0.25f, 8);
	std::vector<size_t> petrolSlots;
	for (const auto& cycle : petrol) {
		size_t count = 0;
		for (size_t slot = 0; slot < 4; slot++) {
			if (cycle[slot]) {
				count++;
				petrolSlots.push_back(slot);
			}
		}
		EXPECT_EQ(1u, count);
	}
	ASSERT_EQ(8u, petrolSlots.size());
	for (size_t cycle = 1; cycle < petrolSlots.size(); cycle++) {
		EXPECT_NE(petrolSlots[cycle - 1], petrolSlots[cycle]);
	}
}

TEST(LpgBlending, PetrolShareTableUsesVeAxesPlusPressureAdder) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	setGasDeltaP(100);
	bringLpgToActive();

	setTable(config->lpgPetrolShareTable, 0.0f);
	config->lpgPetrolShareTable[3][5] = 40;
	engine->engineState.veTableYAxis = config->veLoadBins[3];
	runBlendFueling(BLEND_CYCLE_MASS, config->veRpmBins[5]);
	EXPECT_NEAR(0.4f, lpg.getTargetPetrolShare(), 1e-3);
	EXPECT_NEAR(40, (float)lpg.lpgTargetPetrolSharePct, 0.02);

	// moving the VE axis moves the petrol share map with it
	const uint16_t movedRpm = (config->veRpmBins[5] + config->veRpmBins[6]) / 2;
	config->veRpmBins[5] = movedRpm;
	runBlendFueling(BLEND_CYCLE_MASS, movedRpm);
	EXPECT_NEAR(0.4f, lpg.getTargetPetrolShare(), 1e-3);

	// gas pressure adder on top of the map
	setArrayValues(config->lpgPressurePetrolAdder, 10);
	lpgTick(1);
	runBlendFueling(BLEND_CYCLE_MASS, movedRpm);
	EXPECT_NEAR(0.5f, lpg.getTargetPetrolShare(), 1e-3);
	EXPECT_NEAR(10, (float)lpg.lpgPressureAdderPct, 0.02);

	// adder follows the curve on the delta P axis
	setArrayValues(config->lpgPressurePetrolAdder, 0);
	config->lpgPressurePetrolAdder[2] = 30;
	ASSERT_NEAR(100, (float)config->lpgPressurePetrolAdderBins[2], 0.1);
	runBlendFueling(BLEND_CYCLE_MASS, movedRpm);
	EXPECT_NEAR(0.7f, lpg.getTargetPetrolShare(), 1e-3);

	// and is clamped to 100%
	config->lpgPressurePetrolAdder[2] = 90;
	runBlendFueling(BLEND_CYCLE_MASS, movedRpm);
	EXPECT_NEAR(1.0f, lpg.getTargetPetrolShare(), 1e-6);
}

TEST(LpgBlending, PressureAdderNeedsPressureSensor) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	setArrayValues(config->lpgPressurePetrolAdder, 25);
	lpgTick(1);
	runBlendFueling();
	EXPECT_NEAR(0, lpg.getTargetPetrolShare(), 1e-6);
}

TEST(LpgBlending, SimultaneousSplitsTheDoseExactly) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	config->lpgMinPetrolBlendPw = 0;
	forcePetrolShare(30);

	EXPECT_NEAR(0.3f, runBlendFueling(), 1e-6);
	for (size_t cylinder = 0; cylinder < 4; cylinder++) {
		const float petrol = engine->engineState.injectionMass[cylinder];
		const float gas = lpg.getCylinderLpgMass(cylinder);
		EXPECT_NEAR(0.3f * BLEND_CYCLE_MASS, petrol, 1e-7) << cylinder;
		EXPECT_NEAR(0.7f * BLEND_CYCLE_MASS, gas, 1e-7) << cylinder;
		// equal stoichiometric ratios: both doses add up to the requested fuel
		EXPECT_NEAR(BLEND_CYCLE_MASS, petrol + gas, 1e-7) << cylinder;
		EXPECT_FALSE(lpg.isCylinderAlternating(cylinder));
	}
	EXPECT_EQ(LpgActiveBlendMode::Simultaneous, lpg.getActiveBlendMode());
	EXPECT_NEAR(0.7f, lpg.getLpgFuelFraction(), 1e-6);
	EXPECT_TRUE(lpg.lpgBlending);

	// fuel flow telemetry: 2000 rpm is 60 ms per cycle
	const float cyclesPerSecond = 1000.0f / 60;
	EXPECT_NEAR(4 * 0.3f * BLEND_CYCLE_MASS * cyclesPerSecond, lpg.lpgPetrolBlendFlowGs, 1e-4);
	EXPECT_NEAR(4 * 0.7f * BLEND_CYCLE_MASS * cyclesPerSecond, lpg.lpgFuelFlowGs, 1e-4);
	EXPECT_NEAR(30, (float)lpg.lpgEffectivePetrolSharePct, 0.02);

	// the override is published and wins over the maps
	setTable(config->lpgPetrolShareTable, 80.0f);
	lpgTick(1);
	EXPECT_TRUE(lpg.lpgBlendOverrideActive);
	runBlendFueling();
	EXPECT_NEAR(0.3f, lpg.getTargetPetrolShare(), 1e-6);
}

TEST(LpgBlending, ShortPetrolPulseClampsOrAutoAlternates) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	forceSequentialInjection();
	forcePetrolShare(10);
	config->lpgMinPetrolBlendPw = 1.5f;

	NiceMock<MockInjectorModel2> petrolInjector;
	engine->module<InjectorModelPrimary>().set(&petrolInjector);
	EXPECT_CALL(petrolInjector, getInjectionDuration(_)).WillRepeatedly(Return(1.0f));

	config->lpgBelowMinPwStrategy = lpg_min_pw_strategy_e::ClampToLpg;
	runBlendFueling();
	EXPECT_EQ(LpgActiveBlendMode::PureLpg, lpg.getActiveBlendMode());
	EXPECT_FLOAT_EQ(0, engine->engineState.injectionMass[0]);
	EXPECT_NEAR(BLEND_CYCLE_MASS, lpg.getCylinderLpgMass(0), 1e-7);

	// the 10% share is delivered as whole petrol cycles instead
	config->lpgBelowMinPwStrategy = lpg_min_pw_strategy_e::AutoAlternating;
	EXPECT_FLOAT_EQ(1, runBlendFueling());
	EXPECT_EQ(LpgActiveBlendMode::AutoAlternating, lpg.getActiveBlendMode());
	for (size_t cylinder = 0; cylinder < 4; cylinder++) {
		EXPECT_TRUE(lpg.isCylinderAlternating(cylinder)) << cylinder;
		EXPECT_NEAR(BLEND_CYCLE_MASS, engine->engineState.injectionMass[cylinder], 1e-7);
		EXPECT_NEAR(BLEND_CYCLE_MASS, lpg.getCylinderLpgMass(cylinder), 1e-7);
	}
	EXPECT_NEAR(0.9f, lpg.getLpgFuelFraction(), 1e-6);
	size_t petrolCharges = 0;
	for (size_t cycle = 0; cycle < 10; cycle++) {
		for (size_t index = 0; index < 4; index++) {
			petrolCharges += lpg.takeInjectionFuelDecision(getCylinderNumberAtIndex(index), true) ? 1 : 0;
		}
	}
	EXPECT_EQ(4u, petrolCharges);

	// a long enough petrol pulse goes back to the simultaneous split
	EXPECT_CALL(petrolInjector, getInjectionDuration(_)).WillRepeatedly(Return(3.0f));
	runBlendFueling();
	EXPECT_EQ(LpgActiveBlendMode::Simultaneous, lpg.getActiveBlendMode());
	EXPECT_FALSE(lpg.isCylinderAlternating(0));
	EXPECT_NEAR(0.1f * BLEND_CYCLE_MASS, engine->engineState.injectionMass[0], 1e-7);
}

TEST(LpgBlending, AlternatingSpreadsWholePetrolChargesOverCylinders) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	forceSequentialInjection();
	config->lpgBlendMode = lpg_blend_mode_e::Alternating;
	forcePetrolShare(25);

	EXPECT_FLOAT_EQ(1, runBlendFueling());
	EXPECT_EQ(LpgActiveBlendMode::Alternating, lpg.getActiveBlendMode());
	for (size_t cylinder = 0; cylinder < 4; cylinder++) {
		ASSERT_TRUE(lpg.isCylinderAlternating(cylinder)) << cylinder;
		// either fuel gets its whole dose in its cycles
		EXPECT_NEAR(BLEND_CYCLE_MASS, engine->engineState.injectionMass[cylinder], 1e-7);
		EXPECT_NEAR(BLEND_CYCLE_MASS, lpg.getCylinderLpgMass(cylinder), 1e-7);
	}
	EXPECT_NEAR(0.75f, lpg.getLpgFuelFraction(), 1e-6);

	size_t perCylinder[4] = {};
	for (size_t cycle = 0; cycle < 8; cycle++) {
		size_t inCycle = 0;
		for (size_t index = 0; index < 4; index++) {
			const size_t cylinder = getCylinderNumberAtIndex(index);
			if (lpg.takeInjectionFuelDecision(cylinder, true)) {
				inCycle++;
				perCylinder[cylinder]++;
			}
		}
		EXPECT_EQ(1u, inCycle) << cycle;
	}
	for (size_t cylinder = 0; cylinder < 4; cylinder++) {
		EXPECT_EQ(2u, perCylinder[cylinder]) << cylinder;
	}

	// the follower pulse of a charge repeats the leader decision
	const bool leader = lpg.takeInjectionFuelDecision(2, true);
	EXPECT_EQ(leader, lpg.takeInjectionFuelDecision(2, false));
}

TEST(LpgBlending, AlternatingNeedsSequentialPetrolInjection) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	config->lpgBlendMode = lpg_blend_mode_e::Alternating;
	config->lpgMinPetrolBlendPw = 0;
	forcePetrolShare(25);
	engineConfiguration->injectionMode = IM_BATCH;

	runBlendFueling();
	EXPECT_FALSE(lpg.isCylinderAlternating(0));
	EXPECT_EQ(LpgActiveBlendMode::Simultaneous, lpg.getActiveBlendMode());
	EXPECT_NEAR(0.25f * BLEND_CYCLE_MASS, engine->engineState.injectionMass[0], 1e-7);
}

TEST(LpgBlending, AlternatingInjectionEventsDeliverOneFuelPerCharge) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	forceSequentialInjection();
	config->lpgBlendMode = lpg_blend_mode_e::Alternating;
	forcePetrolShare(50);
	runBlendFueling(0.020f);
	ASSERT_TRUE(lpg.isCylinderAlternating(0));

	engine->engineState.injectionOffset = 0;
	engine->engineState.injectionDuration = 0;
	engine->engineState.shouldUpdateInjectionTiming = true;
	engineConfiguration->injectionTimingMode = InjectionTimingMode::Start;
	// petrol pulse of cylinder 1 at 0 degrees, its LPG pulse at 100 degrees
	config->lpgInjectionTimingOffset = 100;

	InjectionEvent event;
	event.setIndex(0);
	ASSERT_TRUE(event.update());
	ASSERT_NEAR(0, event.injectionStartAngle, 1e-3);
	ASSERT_NEAR(100, event.lpgStartAngle, 1e-3);

	size_t petrolCharges = 0;
	for (size_t cycle = 0; cycle < 4; cycle++) {
		event.onTriggerTooth(getTimeNowNt(), 0, 50);
		const int afterPetrolWindow = engine->scheduler.size();
		event.onTriggerTooth(getTimeNowNt(), 50, 150);
		const int afterLpgWindow = engine->scheduler.size();
		// exactly one pulse (open + close) per charge, never both fuels
		EXPECT_EQ(2, afterLpgWindow) << cycle;
		const bool petrolCharge = afterPetrolWindow == 2;
		if (!petrolCharge) {
			EXPECT_EQ(0, afterPetrolWindow) << cycle;
		}
		petrolCharges += petrolCharge ? 1 : 0;
		// slot 0 starts at phase 0: LPG first, then strictly alternating
		EXPECT_EQ(cycle % 2 == 1, petrolCharge) << cycle;
		eth.clearQueuePreservingTime();
	}
	EXPECT_EQ(2u, petrolCharges);
}

TEST(LpgBlending, AlternatingIgnitionUsesTheTableOfTheChargeFuel) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	EXPECT_CALL(*eth.mockAirmass, getAirmass(_, _)).WillRepeatedly(Return(AirmassResult{0.1008f, 50.0f}));
	auto& lpg = getLpg();
	engineConfiguration->useSeparateAdvanceForIdle = false;
	setTable(config->ignitionTable, 20.0f);
	setTable(config->lpgIgnitionTable, 30.0f);
	config->lpgUseIgnitionTable = true;
	bringLpgToActive();
	forceSequentialInjection();
	config->lpgBlendMode = lpg_blend_mode_e::Alternating;
	forcePetrolShare(50);

	// first pass sets the alternating flags, second computes the per cylinder timing
	engine->periodicFastCallback();
	engine->periodicFastCallback();
	for (size_t cylinder = 0; cylinder < 4; cylinder++) {
		ASSERT_TRUE(lpg.isCylinderAlternating(cylinder)) << cylinder;
		// same corrections on both tables, 10 degrees apart in the base table
		EXPECT_NEAR(10, lpg.getCylinderSparkAdvance(cylinder, false) - lpg.getCylinderSparkAdvance(cylinder, true), 1e-3) << cylinder;
		// the logged timing is the share weighted blend
		EXPECT_NEAR(lpg.getCylinderSparkAdvance(cylinder, true) + 5, engine->engineState.timingAdvance[cylinder], 1e-3) << cylinder;
	}

	initializeIgnitionActions();
	ASSERT_TRUE(engine->ignitionEvents.isReady);
	size_t petrolSparks = 0;
	for (size_t index = 0; index < 4; index++) {
		const size_t cylinder = getCylinderNumberAtIndex(index);
		const float planned = engine->outputChannels.ignitionAdvanceCyl[index];
		const float petrolTiming = lpg.getCylinderSparkAdvance(cylinder, true);
		const float lpgTiming = lpg.getCylinderSparkAdvance(cylinder, false);
		const bool petrolSpark = std::abs(planned - petrolTiming) < 0.05f;
		EXPECT_TRUE(petrolSpark || std::abs(planned - lpgTiming) < 0.05f) << index;
		// the charge this spark ignites gets the same fuel
		EXPECT_EQ(petrolSpark, lpg.takeInjectionFuelDecision(cylinder, true)) << index;
		// 50%: petrol on every second cylinder in firing order
		EXPECT_EQ(index % 2 == 1, petrolSpark) << index;
		petrolSparks += petrolSpark ? 1 : 0;
	}
	EXPECT_EQ(2u, petrolSparks);
}

TEST(LpgBlending, SimultaneousIgnitionBlendsPerCylinder) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	EXPECT_CALL(*eth.mockAirmass, getAirmass(_, _)).WillRepeatedly(Return(AirmassResult{0.1008f, 50.0f}));
	auto& lpg = getLpg();
	engineConfiguration->useSeparateAdvanceForIdle = false;
	setTable(config->ignitionTable, 20.0f);
	setTable(config->lpgIgnitionTable, 30.0f);
	config->lpgUseIgnitionTable = true;
	config->lpgMinPetrolBlendPw = 0;
	bringLpgToActive();
	forcePetrolShare(30);

	engine->periodicFastCallback();
	engine->periodicFastCallback();
	for (size_t cylinder = 0; cylinder < 4; cylinder++) {
		EXPECT_NEAR(0.7f, lpg.getCylinderLpgFraction(cylinder), 1e-6);
		EXPECT_NEAR(lpg.getCylinderSparkAdvance(cylinder, true) + 7, engine->engineState.timingAdvance[cylinder], 1e-3) << cylinder;
	}
}

TEST(LpgBlending, DutyCycleRescueAddsOnlyTheNeededPetrol) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	config->lpgMaxDutyCycle = 50;
	config->lpgDutyCycleAction = lpg_dc_action_e::AddPetrol;
	config->lpgMinPetrolBlendPw = 0;

	// 200 mg at 2.5 g/s is an 80 ms pulse, the cycle is 60 ms
	runBlendFueling(0.200f);
	EXPECT_TRUE(lpg.lpgDutyCycleLimited);
	EXPECT_NEAR(50, (float)lpg.lpgDutyCycle, 0.1);
	const float rescue = lpg.getTargetPetrolShare();
	EXPECT_GT(rescue, 0.5f);
	EXPECT_LT(rescue, 0.7f);
	EXPECT_NEAR(100 * rescue, (float)lpg.lpgDcRescueSharePct, 0.02);
	EXPECT_NEAR(0.200f * rescue, engine->engineState.injectionMass[0], 1e-6);
	EXPECT_NEAR(0.200f * (1 - rescue), lpg.getCylinderLpgMass(0), 1e-6);

	// the map already asks for more petrol than needed: no rescue on top
	forcePetrolShare(80);
	runBlendFueling(0.200f);
	EXPECT_NEAR(0.8f, lpg.getTargetPetrolShare(), 1e-6);
	EXPECT_NEAR(0, (float)lpg.lpgDcRescueSharePct, 0.02);

	// whole-cycle LPG pulses cannot respect the limit: duty cycle limited points blend simultaneously
	forceSequentialInjection();
	config->lpgBlendMode = lpg_blend_mode_e::Alternating;
	forcePetrolShare(10);
	runBlendFueling(0.200f);
	EXPECT_FALSE(lpg.isCylinderAlternating(0));
	EXPECT_EQ(LpgActiveBlendMode::Simultaneous, lpg.getActiveBlendMode());
}

TEST(LpgBlending, LtftLearningPausedWhileBlending) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	config->lpgLtftEnabled = true;
	config->lpgMinPetrolBlendPw = 0;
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
	InjectionMassComponents parts;
	parts.cycleFuelMass = BLEND_CYCLE_MASS;
	parts.durationMultiplier = 1;
	parts.accelFuelMass = 0;
	parts.isCranking = false;

	forcePetrolShare(30);
	for (int i = 0; i < 200; i++) {
		lpg.updateFueling(rpm, load, parts, 1, 0, rich);
	}
	EXPECT_FLOAT_EQ(0, lpg.getLtft().getTrim(0, 5, 5));
	EXPECT_FALSE(lpg.allowPetrolLtftLearning());

	// all petrol while on LPG: the petrol trims may learn again, the LPG trims may not
	forcePetrolShare(100);
	lpg.updateFueling(rpm, load, parts, 1, 0, rich);
	EXPECT_TRUE(lpg.allowPetrolLtftLearning());
	EXPECT_FLOAT_EQ(0, lpg.getLtft().getTrim(0, 5, 5));

	// pure LPG learns
	forcePetrolShare(0);
	for (int i = 0; i < 200; i++) {
		lpg.updateFueling(rpm, load, parts, 1, 0, rich);
	}
	EXPECT_GT(lpg.getLtft().getTrim(0, 5, 5), 0);
	EXPECT_FALSE(lpg.allowPetrolLtftLearning());
}

TEST(LpgBlending, OverrideIsClearedAtIgnitionOff) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configureLpgForTest();
	forcePetrolShare(30);
	getLpg().onIgnitionStateChanged(false);
	EXPECT_FALSE(config->lpgBlendOverrideEnable);
}

TEST(LpgBlending, DebugCylinderGetsPetrolFuelAndTiming) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	config->lpgDebugCylinderFuel[2] = lpg_cylinder_fuel_e::Petrol;
	lpgTick(5);
	runBlendFueling();

	EXPECT_FLOAT_EQ(BLEND_CYCLE_MASS, engine->engineState.injectionMass[2]);
	EXPECT_FLOAT_EQ(0, lpg.getCylinderLpgMass(2));
	EXPECT_FLOAT_EQ(1, lpg.getCylinderPetrolShare(2));
	// the ignition blend follows the LPG fraction of the cylinder
	EXPECT_FLOAT_EQ(0, lpg.getCylinderLpgFraction(2));
	for (size_t cylinder : { 0, 1, 3 }) {
		EXPECT_FLOAT_EQ(0, engine->engineState.injectionMass[cylinder]) << cylinder;
		EXPECT_NEAR(BLEND_CYCLE_MASS, lpg.getCylinderLpgMass(cylinder), 1e-7) << cylinder;
		EXPECT_FLOAT_EQ(1, lpg.getCylinderLpgFraction(cylinder)) << cylinder;
	}
	EXPECT_NEAR(0.75f, lpg.getLpgFuelFraction(), 1e-6);
	// mixed exhaust: neither LTFT bank learns
	EXPECT_FALSE(lpg.allowPetrolLtftLearning());
}

static void enablePumpOff() {
	config->lpgFuelPumpOffOnLpg = true;
	config->lpgFuelPumpOffDelay = 2;
	config->lpgFuelPumpRestartPressure = 0;
	config->lpgFuelPumpPressureHysteresis = 30;
}

TEST(LpgFuelPump, OffAfterDelayOnPureLpgOnAgainForPetrol) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	enablePumpOff();
	runBlendFueling();
	lpgTick(10);
	EXPECT_FALSE(lpg.isFuelPumpHeldOff());
	lpgTick(2000);
	EXPECT_TRUE(lpg.isFuelPumpHeldOff());
	EXPECT_TRUE(lpg.lpgFuelPumpOff);

	// the fuel pump module follows, prime included
	FuelPumpController& pump = *engine->module<FuelPumpController>();
	engineConfiguration->startUpFuelPumpDuration = 10;
	pump.onIgnitionStateChanged(true);
	pump.onSlowCallback();
	EXPECT_FALSE(pump.isFuelPumpOn);

	// any petrol share turns it on at once
	config->lpgMinPetrolBlendPw = 0;
	forcePetrolShare(30);
	runBlendFueling();
	lpgTick(1);
	EXPECT_FALSE(lpg.isFuelPumpHeldOff());
	pump.onSlowCallback();
	EXPECT_TRUE(pump.isFuelPumpOn);
}

TEST(LpgFuelPump, StaysOnWhenDisabledOrCylinderOnPetrol) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	runBlendFueling();
	lpgTick(3000);
	EXPECT_FALSE(lpg.isFuelPumpHeldOff());

	enablePumpOff();
	config->lpgDebugCylinderFuel[1] = lpg_cylinder_fuel_e::Petrol;
	lpgTick(1);
	runBlendFueling();
	lpgTick(3000);
	EXPECT_FALSE(lpg.isFuelPumpHeldOff());
}

TEST(LpgFuelPump, OnImmediatelyWhenLeavingLpg) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	enablePumpOff();
	runBlendFueling();
	lpgTick(3000);
	ASSERT_TRUE(lpg.isFuelPumpHeldOff());

	pressLpgButton();
	EXPECT_EQ(LpgState::Off, lpg.getState());
	EXPECT_FALSE(lpg.isFuelPumpHeldOff());
}

TEST(LpgFuelPump, LowRailPressureRunsThePump) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	bringLpgToActive();
	enablePumpOff();
	config->lpgFuelPumpRestartPressure = 250;
	Sensor::setMockValue(SensorType::FuelPressureLow, 300);
	runBlendFueling();
	lpgTick(3000);
	EXPECT_TRUE(lpg.isFuelPumpHeldOff());

	Sensor::setMockValue(SensorType::FuelPressureLow, 240);
	lpgTick(1);
	EXPECT_FALSE(lpg.isFuelPumpHeldOff());
	EXPECT_TRUE(lpg.lpgFuelPumpPressureRestart);

	// hysteresis
	Sensor::setMockValue(SensorType::FuelPressureLow, 270);
	lpgTick(1);
	EXPECT_FALSE(lpg.isFuelPumpHeldOff());
	Sensor::setMockValue(SensorType::FuelPressureLow, 285);
	lpgTick(1);
	EXPECT_TRUE(lpg.isFuelPumpHeldOff());

	// a failed sensor keeps the pump running
	Sensor::setInvalidMockValue(SensorType::FuelPressureLow);
	lpgTick(1);
	EXPECT_FALSE(lpg.isFuelPumpHeldOff());
}

static void smoothSwitchToLpg() {
	configureLpgForTest();
	config->lpgSmoothSwitchEnabled = true;
	config->lpgSmoothSwitchCycles = 4;
	config->lpgMinPetrolBlendPw = 0;
	lpgTestRunEngine(2000);
	getLpg().setRevolutionCounterForUnitTest(0);
	lpgTick(10);
	ASSERT_EQ(LpgState::ValvePriming, getLpg().getState());
	lpgTick(600);
	ASSERT_EQ(LpgState::Switching, getLpg().getState());
}

TEST(LpgSmoothSwitch, RampsFromPetrolToLpg) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	smoothSwitchToLpg();
	EXPECT_TRUE(lpg.isTransitionActive());
	EXPECT_TRUE(lpg.lpgValveOpen);

	runBlendFueling();
	EXPECT_NEAR(1, lpg.getEffectivePetrolShare(), 1e-6);
	EXPECT_NEAR(BLEND_CYCLE_MASS, engine->engineState.injectionMass[0], 1e-7);
	EXPECT_FLOAT_EQ(0, lpg.getCylinderLpgMass(0));

	// one engine cycle is two revolutions, a quarter of the ramp each
	const float expected[] = { 0.75f, 0.5f, 0.25f };
	for (size_t step = 0; step < 3; step++) {
		lpg.setRevolutionCounterForUnitTest(2 * (step + 1));
		lpgTick(5);
		ASSERT_EQ(LpgState::Switching, lpg.getState()) << step;
		runBlendFueling();
		EXPECT_NEAR(expected[step], lpg.getEffectivePetrolShare(), 1e-5) << step;
		EXPECT_NEAR(expected[step] * BLEND_CYCLE_MASS, engine->engineState.injectionMass[0], 1e-6) << step;
		EXPECT_NEAR((1 - expected[step]) * BLEND_CYCLE_MASS, lpg.getCylinderLpgMass(0), 1e-6) << step;
		// mixed exhaust during the ramp: neither trim bank learns
		EXPECT_FALSE(lpg.allowPetrolLtftLearning());
	}

	lpg.setRevolutionCounterForUnitTest(8);
	lpgTick(5);
	EXPECT_EQ(LpgState::Active, lpg.getState());
	EXPECT_FALSE(lpg.isTransitionActive());
	runBlendFueling();
	EXPECT_NEAR(0, lpg.getEffectivePetrolShare(), 1e-6);
	EXPECT_EQ(LpgActiveBlendMode::PureLpg, lpg.getActiveBlendMode());
}

TEST(LpgSmoothSwitch, RampStopsAtTheMapShare) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	smoothSwitchToLpg();
	forcePetrolShare(50);
	runBlendFueling();

	lpg.setRevolutionCounterForUnitTest(2);
	lpgTick(5);
	runBlendFueling();
	EXPECT_NEAR(0.75f, lpg.getEffectivePetrolShare(), 1e-5);
	lpg.setRevolutionCounterForUnitTest(4);
	lpgTick(5);
	EXPECT_EQ(LpgState::Active, lpg.getState());
	runBlendFueling();
	EXPECT_NEAR(0.5f, lpg.getEffectivePetrolShare(), 1e-6);
}

TEST(LpgSmoothSwitch, ManualSwitchToPetrolRampsBeforeClosingValves) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	smoothSwitchToLpg();
	lpg.setRevolutionCounterForUnitTest(8);
	lpgTick(5);
	ASSERT_EQ(LpgState::Active, lpg.getState());
	runBlendFueling();

	pressLpgButton();
	EXPECT_FALSE(lpg.isDriverRequestingLpg());
	ASSERT_EQ(LpgState::SwitchingToPetrol, lpg.getState());
	EXPECT_TRUE(lpg.isTransitionActive());
	EXPECT_TRUE(lpg.lpgValveOpen);
	EXPECT_TRUE(lpg.isLpgInjectionActive());

	const float expected[] = { 0.25f, 0.5f, 0.75f };
	for (size_t step = 0; step < 3; step++) {
		lpg.setRevolutionCounterForUnitTest(8 + 2 * (step + 1));
		lpgTick(5);
		ASSERT_EQ(LpgState::SwitchingToPetrol, lpg.getState()) << step;
		EXPECT_TRUE(lpg.lpgValveOpen) << step;
		runBlendFueling();
		EXPECT_NEAR(expected[step], lpg.getEffectivePetrolShare(), 1e-5) << step;
		EXPECT_NEAR((1 - expected[step]) * BLEND_CYCLE_MASS, lpg.getCylinderLpgMass(0), 1e-6) << step;
	}

	// 100% petrol reached: only now the gas valves close
	lpg.setRevolutionCounterForUnitTest(16);
	lpgTick(5);
	EXPECT_EQ(LpgState::Off, lpg.getState());
	EXPECT_FALSE(lpg.lpgValveOpen);
	EXPECT_FALSE(lpg.lpgTankValveOpen);
	EXPECT_FALSE(lpg.isLpgInjectionActive());
	EXPECT_FLOAT_EQ(1, runBlendFueling());
}

TEST(LpgSmoothSwitch, FaultSkipsTheRamp) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	setGasDeltaP(120);
	smoothSwitchToLpg();
	lpg.setRevolutionCounterForUnitTest(2);
	lpgTick(5);
	ASSERT_TRUE(lpg.isTransitionActive());

	setGasDeltaP(10);
	lpgTick(1);
	lpgTick(1100);
	EXPECT_EQ(LpgState::EmergencyFallback, lpg.getState());
	EXPECT_FALSE(lpg.isTransitionActive());
	EXPECT_FALSE(lpg.lpgValveOpen);
	EXPECT_FALSE(lpg.isLpgInjectionActive());
}

TEST(LpgSmoothSwitch, EngineStopSkipsTheRamp) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	auto& lpg = getLpg();
	smoothSwitchToLpg();
	lpg.setRevolutionCounterForUnitTest(8);
	lpgTick(5);
	ASSERT_EQ(LpgState::Active, lpg.getState());
	runBlendFueling();
	pressLpgButton();
	ASSERT_EQ(LpgState::SwitchingToPetrol, lpg.getState());

	lpgTestRunEngine(0);
	lpgTick(1);
	EXPECT_EQ(LpgState::Off, lpg.getState());
	EXPECT_FALSE(lpg.lpgValveOpen);
	EXPECT_FALSE(lpg.isTransitionActive());
}
