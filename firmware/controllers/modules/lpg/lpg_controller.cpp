/**
 * @file lpg_controller.cpp
 * @brief Sequential LPG controller, see lpg_controller.h and docs/AI/lpg_system.md
 */

#include "pch.h"

#include "lpg_controller.h"
#include "lpg_sensors.h"
#include "fuel_math.h"
#include "engine_math.h"
#include "firing_order.h"
#include "bench_test.h"
#include "backup_ram.h"

static constexpr uint32_t LPG_SLOW_BLINK_HALF_PERIOD_MS = 500;
static constexpr uint32_t LPG_FAST_BLINK_HALF_PERIOD_MS = 100;
// an armed emergency start gives up if the engine is not cranked within this time
static constexpr float LPG_EMERGENCY_ARM_TIMEOUT_SEC = 30;
static constexpr uint16_t LPG_BEEP_SHORT_MS = 100;
static constexpr uint16_t LPG_BEEP_GAP_MS = 100;
static constexpr uint16_t LPG_BEEP_ALARM_MS = 300;
static constexpr uint8_t LPG_ALARM_BEEPS = 5;
#if EFI_BACKUP_SRAM
// upper nibble marks a stored driver choice, a blank backup register reads as "no choice"
static constexpr uint32_t LPG_REQUEST_MARKER = 0xA0;
#endif // EFI_BACKUP_SRAM

static void setLpgOutput(OutputPin& pin, bool value) {
	if (isRunningBenchTest() && getOutputOnTheBenchTest() == &pin) {
		return;
	}
	pin.setValue(value);
}

template <typename TTable>
static bool isTableAllZero(const TTable& table) {
	for (const auto& row : table) {
		for (const auto& cell : row) {
			if (static_cast<float>(cell) != 0) {
				return false;
			}
		}
	}
	return true;
}

static void setLpgPressureAdderDefaults() {
	static const float adderBins[] = { 50, 75, 100, 125, 150, 175, 200, 250 };
	copyArray(config->lpgPressurePetrolAdderBins, adderBins);
	setArrayValues(config->lpgPressurePetrolAdder, 0);
}

void setLpgDefaultConfiguration() {
	engineConfiguration->lpgEnabled = false;

	// typical 4.7k NTC gas / reducer temperature senders
	for (auto* sensor : { &engineConfiguration->lpgGasTempSensor, &engineConfiguration->lpgReducerTempSensor }) {
		sensor->config.tempC_1 = 0;
		sensor->config.tempC_2 = 25;
		sensor->config.tempC_3 = 80;
		sensor->config.resistance_1 = 15800;
		sensor->config.resistance_2 = 4700;
		sensor->config.resistance_3 = 600;
		sensor->config.bias_resistor = 2700;
	}
	for (auto* sensor : { &engineConfiguration->lpgPressureSensor, &engineConfiguration->lpgMapSensor }) {
		sensor->v1 = 0.5f;
		sensor->value1 = 0;
		sensor->v2 = 4.5f;
		sensor->value2 = 400;
	}

	config->lpgStartupMode = lpg_startup_mode_e::RememberLast;
	config->lpgPressureMode = lpg_pressure_mode_e::Absolute;
	config->lpgMapSource = lpg_map_source_e::EngineMap;
	config->lpgDutyCycleAction = lpg_dc_action_e::AddPetrol;

	config->lpgSwitchDebounceMs = 50;
	config->lpgEmergencyStartHoldTime = 5;
	config->lpgCrankingMultiplier = 1;
	config->lpgMinReducerTemp = 30;
	config->lpgMinCoolantTemp = 35;
	config->lpgTempHysteresis = 5;
	config->lpgWarmStartCoolantTemp = 60;
	config->lpgSwitchDelayAfterStart = 30;
	config->lpgWarmStartDelay = 5;
	config->lpgSwitchMinRpm = 1200;
	config->lpgSwitchMaxRpm = 3500;
	config->lpgSwitchMaxMap = 90;
	config->lpgSwitchMaxTps = 5;
	config->lpgPrimingDuration = 500;
	config->lpgTankValveLead = 100;
	config->lpgCylinderSwitchDelayCycles = 1;
	config->lpgOverlapCycles = 0;
	config->lpgMinDeltaP = 50;
	config->lpgMaxDeltaP = 250;
	config->lpgFaultDebounceMs = 1000;
	config->lpgMinGasTempSafety = -10;
	config->lpgMinReducerTempSafety = 15;
	config->lpgMaxDutyCycle = 85;
	config->lpgSensorMinVoltage = 0.15f;
	config->lpgSensorMaxVoltage = 4.85f;
	config->lpgSensorFaultDebounceMs = 500;
	config->lpgTankFilterTimeConstant = 20;
	config->lpgTankReservePercent = 15;

	config->lpgStoichRatio = 15.5f;
	config->lpgInjectorFlow = 2.5f;
	config->lpgReferenceDeltaP = 100;
	config->lpgMinPulseWidth = 1.5f;
	config->lpgInjectionTimingOffset = 0;
	config->lpgWallWettingScale = 0;
	config->lpgAeMultiplier = 1;
	config->lpgMinPetrolBlendPw = 1.5f;

	static const float deadTimeBattBins[] = { 8, 9, 10, 11, 12, 13, 14, 15 };
	static const float deadTimeMs[] = { 3.2f, 2.7f, 2.35f, 2.1f, 1.9f, 1.75f, 1.65f, 1.55f };
	static const uint16_t deadTimePressureBins[] = { 50, 100, 150, 200 };
	copyArray(config->lpgDeadTimeBattBins, deadTimeBattBins);
	copyArray(config->lpgDeadTimePressureBins, deadTimePressureBins);
	for (size_t row = 0; row < efi::size(config->lpgDeadTimeTable); row++) {
		copyArray(config->lpgDeadTimeTable[row], deadTimeMs);
	}

	static const float shortPulseBins[] = { 0.5f, 1, 1.5f, 2, 2.5f, 3, 4, 5 };
	copyArray(config->lpgShortPulseBins, shortPulseBins);
	setArrayValues(config->lpgShortPulseAdder, 0);

	static const float pwCorrPwBins[] = { 1.5f, 2, 2.5f, 3, 4, 5, 6, 8, 10, 12, 15, 20 };
	static const uint16_t pwCorrRpmBins[] = { 800, 1500, 2000, 2500, 3000, 4000, 5000, 6500 };
	copyArray(config->lpgPwCorrPwBins, pwCorrPwBins);
	copyArray(config->lpgPwCorrRpmBins, pwCorrRpmBins);
	setTable(config->lpgPwCorrectionTable, 1.0f);

	static const float ptPressureBins[] = { 50, 75, 100, 125, 150, 175, 200, 250 };
	static const int16_t ptTempBins[] = { -20, 0, 10, 20, 30, 40, 60, 80 };
	copyArray(config->lpgPtCorrPressureBins, ptPressureBins);
	copyArray(config->lpgPtCorrTempBins, ptTempBins);
	setTable(config->lpgPressureTempCorrTable, 1.0f);

	setTable(config->lpgPetrolShareTable, 0.0f);
	setLpgPressureAdderDefaults();
	config->lpgPressureAdderSource = lpg_pressure_adder_source_e::DeltaP;
	config->lpgBlendMode = lpg_blend_mode_e::Simultaneous;
	config->lpgBelowMinPwStrategy = lpg_min_pw_strategy_e::ClampToLpg;
	config->lpgSmoothSwitchEnabled = false;
	config->lpgSmoothSwitchCycles = 20;
	config->lpgBlendOverrideEnable = false;
	config->lpgBlendOverridePct = 0;
	config->lpgFuelPumpOffOnLpg = false;
	config->lpgFuelPumpOffDelay = 5;
	config->lpgFuelPumpRestartPressure = 0;
	config->lpgFuelPumpPressureHysteresis = 30;

	static const float tankVoltBins[] = { 0.5f, 1.07f, 1.64f, 2.21f, 2.79f, 3.36f, 3.93f, 4.5f };
	static const float tankLevels[] = { 0, 14.5f, 28.5f, 43, 57, 71.5f, 85.5f, 100 };
	copyArray(config->lpgTankLevelVoltBins, tankVoltBins);
	copyArray(config->lpgTankLevelValues, tankLevels);

	setArrayValues(config->lpgCylinderTrim, 0);
	for (auto& fuel : config->lpgDebugCylinderFuel) {
		fuel = lpg_cylinder_fuel_e::Lpg;
	}

	config->lpgUseVeTable = false;
	config->lpgUseIgnitionTable = false;
	config->lpgUseLambdaTable = false;
	config->lpgLtftEnabled = false;
	config->lpgSwitchOnlyBelowTps = false;
	config->lpgDeadTimeUseDeltaP = false;
}

bool lpgApplyDefaultsOrFix() {
	bool changed = false;

	// tunes older than the LPG feature carry zeros in the whole LPG calibration
	if (config->lpgStoichRatio < 5) {
		setLpgDefaultConfiguration();
		changed = true;
	}

	// tunes from before the blending options
	if (!(config->lpgPressurePetrolAdderBins[1] > config->lpgPressurePetrolAdderBins[0])) {
		setLpgPressureAdderDefaults();
		changed = true;
	}
	if (config->lpgSmoothSwitchCycles == 0) {
		config->lpgSmoothSwitchCycles = 20;
		changed = true;
	}

	// seed unused alternative maps from the petrol maps so that enabling one starts neutral
	if (!config->lpgUseVeTable && isTableAllZero(config->lpgVeTable) && !isTableAllZero(config->veTable)) {
		static_assert(sizeof(config->lpgVeTable) == sizeof(config->veTable));
		memcpy(config->lpgVeTable, config->veTable, sizeof(config->lpgVeTable));
		changed = true;
	}
	if (!config->lpgUseIgnitionTable && isTableAllZero(config->lpgIgnitionTable) && !isTableAllZero(config->ignitionTable)) {
		static_assert(sizeof(config->lpgIgnitionTable) == sizeof(config->ignitionTable));
		memcpy(config->lpgIgnitionTable, config->ignitionTable, sizeof(config->lpgIgnitionTable));
		changed = true;
	}
	if (!config->lpgUseLambdaTable && isTableAllZero(config->lpgLambdaTable) && !isTableAllZero(config->lambdaTable)) {
		static_assert(sizeof(config->lpgLambdaTable) == sizeof(config->lambdaTable));
		memcpy(config->lpgLambdaTable, config->lambdaTable, sizeof(config->lpgLambdaTable));
		changed = true;
	}

	return changed;
}

void initLpg() {
	engine->module<LpgController>()->init();
}

// tuning aids, never active after a power cycle or a key cycle
static void clearLpgDebugOverrides() {
	config->lpgBlendOverrideEnable = false;
	for (auto& fuel : config->lpgDebugCylinderFuel) {
		fuel = lpg_cylinder_fuel_e::Lpg;
	}
}

void LpgController::init() {
	clearLpgDebugOverrides();
	m_ltft.init();
	restoreRequest();
}

void LpgController::setDefaultConfiguration() {
	setLpgDefaultConfiguration();
}

void LpgController::onConfigurationChange(engine_configuration_s const* previous) {
	if (previous && previous->lpgEnabled && !engineConfiguration->lpgEnabled) {
		m_fault = LpgFault::None;
		m_emergencyRun = false;
		setState(LpgState::Off, getTimeNowNt());
		resetSequence();
	}
}

void LpgController::onIgnitionStateChanged(bool ignitionOn) {
	// a new key cycle clears a latched fallback
	m_fault = LpgFault::None;
	m_emergencyRun = false;
	m_button.reset();
	setState(LpgState::Off, getTimeNowNt());
	resetSequence();
	if (ignitionOn) {
		restoreRequest();
	} else {
		clearLpgDebugOverrides();
	}
}

void LpgController::onEngineStop() {
	if (m_state != LpgState::EmergencyStart) {
		m_emergencyRun = false;
	}
}

void LpgController::restoreRequest() {
	switch (config->lpgStartupMode) {
	case lpg_startup_mode_e::AlwaysLpg:
		m_requestLpg = true;
		break;
	case lpg_startup_mode_e::AlwaysPetrol:
		m_requestLpg = false;
		break;
	case lpg_startup_mode_e::RememberLast:
	default:
#if EFI_BACKUP_SRAM
	{
		uint32_t stored = backupRamLoad(backup_ram_e::LpgRequest);
		if ((stored & 0xF0) == LPG_REQUEST_MARKER) {
			m_requestLpg = (stored & 0x01) != 0;
		}
	}
#endif // EFI_BACKUP_SRAM
		break;
	}
}

void LpgController::setRequest(bool requestLpg) {
	m_requestLpg = requestLpg;
#if EFI_BACKUP_SRAM
	backupRamSave(backup_ram_e::LpgRequest, LPG_REQUEST_MARKER | (requestLpg ? 1 : 0));
#endif // EFI_BACKUP_SRAM
}

void LpgController::setState(LpgState state, efitick_t nowNt) {
	if (state != m_state) {
		m_state = state;
		m_stateTimer.reset(nowNt);
	}
}

void LpgController::resetSequence() {
	for (size_t i = 0; i < MAX_CYLINDER_COUNT; i++) {
		m_cylinderMode[i] = LpgCylinderMode::Petrol;
		m_cylinderLpgMass[i] = 0;
		m_cylinderPetrolShare[i] = 1;
		m_cylinderLpgFraction[i] = 0;
		m_cylinderAlternating[i] = false;
	}
	m_fuelFraction = 0;
	m_schedulingDuration = 0;
	m_dutyCycleExceeded = false;
	m_rampActive = false;
	m_rampShare = 1;
	m_effectiveShare = 1;
	m_allPetrol = true;
	m_petrolUnused = false;
	m_sparkAdvanceValid = false;
	resetBlendDecisions();
	m_lowPressure.reset();
	m_highPressure.reset();
	m_gasTempLow.reset();
	m_reducerTempLow.reset();
	m_dutyCycleFault.reset();
}

void LpgController::enterFallback(LpgFault fault, efitick_t nowNt) {
	m_fault = fault;
	m_emergencyRun = false;
	setState(LpgState::EmergencyFallback, nowNt);
	resetSequence();
	beep(LPG_ALARM_BEEPS, LPG_BEEP_ALARM_MS, LPG_BEEP_ALARM_MS, nowNt);
	efiPrintf("LPG: fallback to petrol, reason %d", (int)fault);
}

void LpgController::beep(uint8_t count, uint16_t onMs, uint16_t offMs, efitick_t nowNt) {
	m_beepsRemaining = count;
	m_beepOn = count > 0;
	m_beepOnMs = onMs;
	m_beepOffMs = offMs;
	m_beepTimer.reset(nowNt);
}

bool LpgController::isEngineTurning() const {
#if EFI_SHAFT_POSITION_INPUT
	return Sensor::getOrZero(SensorType::Rpm) > 0 && engine->triggerCentral.triggerState.getShaftSynchronized();
#else
	return false;
#endif
}

float LpgController::getValveLeadMs() const {
	return isBrainPinValid(engineConfiguration->lpgTankValvePin) ? (float)config->lpgTankValveLead : 0;
}

uint32_t LpgController::getLpgRevolutionCounter() const {
#if EFI_UNIT_TEST
	if (m_useTestRevolutionCounter) {
		return m_testRevolutionCounter;
	}
#endif
#if EFI_SHAFT_POSITION_INPUT
	return engine->rpmCalculator.getRevolutionCounterSinceStart();
#else
	return 0;
#endif
}

uint32_t LpgController::getEngineCyclesSinceSwitchStart() const {
	uint32_t revolutions = getLpgRevolutionCounter() - m_switchStartRevolution;
	uint32_t revolutionsPerCycle = engine->engineState.engineCycle > 360 ? 2 : 1;
	return revolutions / revolutionsPerCycle;
}

void LpgController::startRamp(float petrolShare) {
	m_rampActive = true;
	m_rampShare = clampF(0, petrolShare, 1);
	m_rampLastRevolution = getLpgRevolutionCounter();
}

void LpgController::advanceRamp(float direction) {
	const uint32_t revolution = getLpgRevolutionCounter();
	const uint32_t revolutions = revolution - m_rampLastRevolution;
	m_rampLastRevolution = revolution;
	const float revolutionsPerCycle = engine->engineState.engineCycle > 360 ? 2 : 1;
	const float cycles = revolutions / revolutionsPerCycle;
	const float fullSwitchCycles = std::max<float>(1, config->lpgSmoothSwitchCycles);
	m_rampShare = clampF(0, m_rampShare + direction * cycles / fullSwitchCycles, 1);
}

float LpgController::getPressurePetrolAdder() const {
	const float pressure = config->lpgPressureAdderSource == lpg_pressure_adder_source_e::GasPressure
		? m_gasPressureAbs : m_deltaP;
	if (!m_hasPressureSensor || !std::isfinite(pressure)) {
		return 0;
	}
	return 0.01f * interpolate2d(pressure, config->lpgPressurePetrolAdderBins, config->lpgPressurePetrolAdder);
}

float LpgController::getMaxLpgFractionForDuty(float fullMass, float rpm, float cycleMs) const {
	const float maxPulse = 0.01f * config->lpgMaxDutyCycle * cycleMs;
	if (m_injector.getInjectionDuration(fullMass, rpm) <= maxPulse) {
		return 1;
	}
	// the pulse grows monotonically with the mass, bisect for the largest LPG fraction that fits
	float low = 0;
	float high = 1;
	for (int i = 0; i < 16; i++) {
		const float middle = 0.5f * (low + high);
		if (m_injector.getInjectionDuration(fullMass * middle, rpm) <= maxPulse) {
			low = middle;
		} else {
			high = middle;
		}
	}
	return low;
}

void LpgController::resetBlendDecisions() {
	m_blend.reset(engineConfiguration->cylindersCount);
	for (size_t i = 0; i < MAX_CYLINDER_COUNT; i++) {
		m_decisionPending[i] = false;
		m_pendingPetrol[i] = false;
		m_chargePetrol[i] = false;
	}
}

void LpgController::refreshSlotMap() {
	const size_t cylinders = engineConfiguration->cylindersCount;
	if (cylinders < 1 || cylinders > MAX_CYLINDER_COUNT) {
		return;
	}
	if (m_blend.getSlots() != cylinders) {
		resetBlendDecisions();
	}
	for (size_t index = 0; index < cylinders; index++) {
		const size_t cylinder = getCylinderNumberAtIndex(index);
		if (cylinder < MAX_CYLINDER_COUNT) {
			m_slotOfCylinder[cylinder] = index;
		}
	}
}

bool LpgController::stepBlend(size_t cylinderNumber) {
	return m_blend.step(m_slotOfCylinder[cylinderNumber], m_cylinderPetrolShare[cylinderNumber]);
}

bool LpgController::isCylinderAlternating(size_t cylinderNumber) const {
	return cylinderNumber < MAX_CYLINDER_COUNT && isLpgInjectionActive() && m_cylinderAlternating[cylinderNumber];
}

bool LpgController::takeSparkFuelDecision(size_t cylinderNumber) {
	if (cylinderNumber >= MAX_CYLINDER_COUNT) {
		return false;
	}
	if (!m_decisionPending[cylinderNumber]) {
		m_pendingPetrol[cylinderNumber] = stepBlend(cylinderNumber);
		m_decisionPending[cylinderNumber] = true;
	}
	return m_pendingPetrol[cylinderNumber];
}

bool LpgController::takeInjectionFuelDecision(size_t cylinderNumber, bool leader) {
	if (cylinderNumber >= MAX_CYLINDER_COUNT) {
		return false;
	}
	if (leader) {
		if (m_decisionPending[cylinderNumber]) {
			m_chargePetrol[cylinderNumber] = m_pendingPetrol[cylinderNumber];
			m_decisionPending[cylinderNumber] = false;
		} else {
			// no spark was planned since the last charge (spark cut, ignition off): keep the fuel ratio
			m_chargePetrol[cylinderNumber] = stepBlend(cylinderNumber);
		}
	}
	return m_chargePetrol[cylinderNumber];
}

bool LpgController::wantsPerCylinderTiming() const {
	return config->lpgUseIgnitionTable && isLpgInjectionActive();
}

void LpgController::setCylinderSparkAdvance(size_t cylinderNumber, angle_t petrolAdvance, angle_t lpgAdvance) {
	if (cylinderNumber >= MAX_CYLINDER_COUNT) {
		return;
	}
	m_sparkAdvancePetrol[cylinderNumber] = petrolAdvance;
	m_sparkAdvanceLpg[cylinderNumber] = lpgAdvance;
	m_sparkAdvanceValid = true;
}

angle_t LpgController::getCylinderSparkAdvance(size_t cylinderNumber, bool petrol) const {
	if (cylinderNumber >= MAX_CYLINDER_COUNT) {
		return 0;
	}
	return petrol ? m_sparkAdvancePetrol[cylinderNumber] : m_sparkAdvanceLpg[cylinderNumber];
}

angle_t LpgController::getSparkAdvance(size_t cylinderNumber, angle_t blendedAdvance) {
	if (!m_sparkAdvanceValid || !wantsPerCylinderTiming() || !isCylinderAlternating(cylinderNumber)) {
		return blendedAdvance;
	}
	return getCylinderSparkAdvance(cylinderNumber, takeSparkFuelDecision(cylinderNumber));
}

bool LpgController::hasOutputs() const {
	if (!isBrainPinValid(engineConfiguration->lpgValvePin)) {
		return false;
	}
	for (size_t i = 0; i < engineConfiguration->cylindersCount; i++) {
		if (!isBrainPinValid(engineConfiguration->lpgInjectionPins[i])) {
			return false;
		}
	}
	return true;
}

bool LpgController::hasCriticalSensorFault() const {
	return lpgPressureSensorFault || lpgMapSensorFault || lpgGasTempSensorFault || lpgReducerTempSensorFault;
}

void LpgController::onFastCallback() {
	efitick_t nowNt = getTimeNowNt();

	updateSensors(nowNt);
	updateButton(nowNt);
	updateStateMachine(nowNt);
	updateCylinderModes();
	updateOutputs(nowNt);
	updateFuelPump(nowNt);
	publish(nowNt);
}

void LpgController::updateSensors(efitick_t nowNt) {
	const bool dedicatedMap = config->lpgMapSource == lpg_map_source_e::DedicatedInput;
	const auto map = dedicatedMap ? Sensor::get(SensorType::LpgManifoldPressure) : Sensor::get(SensorType::Map);
	m_manifoldPressure = map ? map.Value : NAN;
	const float baro = Sensor::get(SensorType::BarometricPressure).value_or(STD_ATMOSPHERE);

	m_hasPressureSensor = Sensor::hasSensor(SensorType::LpgPressure);
	const auto pressure = Sensor::get(SensorType::LpgPressure);
	const bool differential = config->lpgPressureMode == lpg_pressure_mode_e::DifferentialToMap;
	if (pressure) {
		if (differential) {
			m_deltaP = pressure.Value;
			m_gasPressureAbs = map ? pressure.Value + map.Value : NAN;
		} else {
			m_gasPressureAbs = lpgGetAbsoluteGasPressure(pressure.Value, (uint8_t)config->lpgPressureMode, baro, m_manifoldPressure);
			m_deltaP = map ? m_gasPressureAbs - map.Value : NAN;
		}
	} else {
		m_gasPressureAbs = NAN;
		m_deltaP = NAN;
	}

	m_hasGasTempSensor = Sensor::hasSensor(SensorType::LpgGasTemperature);
	const auto gasTemp = Sensor::get(SensorType::LpgGasTemperature);
	m_gasTempC = gasTemp ? gasTemp.Value : NAN;

	m_hasReducerTempSensor = Sensor::hasSensor(SensorType::LpgReducerTemperature);
	const auto reducerTemp = Sensor::get(SensorType::LpgReducerTemperature);
	m_reducerTempC = reducerTemp ? reducerTemp.Value : NAN;

	// open / short circuit detection on the wired inputs
	const float minVoltage = config->lpgSensorMinVoltage;
	const float maxVoltage = config->lpgSensorMaxVoltage;
	auto voltageOutOfRange = [&](SensorType type) {
		const float volts = getLpgSensorVoltage(type);
		return std::isfinite(volts) && (volts < minVoltage || volts > maxVoltage);
	};
	const float sensorDebounce = config->lpgSensorFaultDebounceMs;
	lpgPressureSensorFault = m_pressureSensorFault.update(
		m_hasPressureSensor && (!pressure || voltageOutOfRange(SensorType::LpgPressure)), nowNt, sensorDebounce);
	lpgGasTempSensorFault = m_gasTempSensorFault.update(
		m_hasGasTempSensor && (!gasTemp || voltageOutOfRange(SensorType::LpgGasTemperature)), nowNt, sensorDebounce);
	lpgReducerTempSensorFault = m_reducerTempSensorFault.update(
		m_hasReducerTempSensor && (!reducerTemp || voltageOutOfRange(SensorType::LpgReducerTemperature)), nowNt, sensorDebounce);
	const bool dedicatedMapBroken = dedicatedMap && Sensor::hasSensor(SensorType::LpgManifoldPressure)
		&& (!map || voltageOutOfRange(SensorType::LpgManifoldPressure));
	const bool mapNeeded = m_hasPressureSensor && !differential;
	lpgMapSensorFault = m_mapSensorFault.update(dedicatedMapBroken || (mapNeeded && !map), nowNt, sensorDebounce);

	// temperature switching conditions with return hysteresis, a 0 threshold is not checked
	const float hysteresis = config->lpgTempHysteresis;
	const auto clt = Sensor::get(SensorType::Clt);
	if (config->lpgMinCoolantTemp == 0) {
		m_coolantWarm = true;
	} else if (!clt) {
		m_coolantWarm = false;
	} else if (clt.Value >= config->lpgMinCoolantTemp) {
		m_coolantWarm = true;
	} else if (clt.Value < config->lpgMinCoolantTemp - hysteresis) {
		m_coolantWarm = false;
	}

	if (!m_hasReducerTempSensor || config->lpgMinReducerTemp == 0) {
		m_reducerWarm = true;
	} else if (!std::isfinite(m_reducerTempC)) {
		m_reducerWarm = false;
	} else if (m_reducerTempC >= config->lpgMinReducerTemp) {
		m_reducerWarm = true;
	} else if (m_reducerTempC < config->lpgMinReducerTemp - hysteresis) {
		m_reducerWarm = false;
	}

	// tank sender: first order low pass against slosh
	const auto tank = Sensor::get(SensorType::LpgTankLevel);
	const float dt = m_tankFilterTimer.getElapsedSecondsAndReset(nowNt);
	if (tank) {
		lpgTankLevelRaw = tank.Value;
		if (!std::isfinite(m_tankLevelFiltered)) {
			m_tankLevelFiltered = tank.Value;
		} else {
			const float tau = config->lpgTankFilterTimeConstant;
			const float alpha = tau > 0 ? dt / (tau + dt) : 1;
			m_tankLevelFiltered += clampF(0, alpha, 1) * (tank.Value - m_tankLevelFiltered);
		}
	} else {
		lpgTankLevelRaw = 0;
		m_tankLevelFiltered = NAN;
	}
	lpgTankReserve = std::isfinite(m_tankLevelFiltered) && m_tankLevelFiltered <= config->lpgTankReservePercent;
}

void LpgController::updateButton(efitick_t nowNt) {
	if (!engineConfiguration->lpgEnabled) {
		m_button.reset();
		return;
	}

#if EFI_GPIO_HARDWARE
	const bool raw = isBrainPinValid(engineConfiguration->lpgSwitchPin)
		&& efiReadPin(engineConfiguration->lpgSwitchPin, engineConfiguration->lpgSwitchPinMode);
#else
	const bool raw = false;
#endif
#if EFI_SHAFT_POSITION_INPUT
	const bool engineStopped = engine->rpmCalculator.isStopped();
#else
	const bool engineStopped = true;
#endif

	switch (m_button.update(raw, engineStopped, nowNt, config->lpgSwitchDebounceMs, config->lpgEmergencyStartHoldTime)) {
	case LpgButtonEvent::Toggle:
		if (m_state == LpgState::EmergencyStart) {
			m_emergencyRun = false;
			setRequest(false);
			setState(LpgState::Off, nowNt);
		} else if (m_state == LpgState::EmergencyFallback) {
			// a new press acknowledges the fault and retries LPG
			m_fault = LpgFault::None;
			setRequest(true);
			setState(LpgState::WaitConditions, nowNt);
		} else {
			setRequest(!m_requestLpg);
		}
		beep(1, LPG_BEEP_SHORT_MS, LPG_BEEP_GAP_MS, nowNt);
		break;
	case LpgButtonEvent::EmergencyStart:
		m_fault = LpgFault::None;
		setRequest(true);
		m_emergencyRun = true;
		resetSequence();
		setState(LpgState::EmergencyStart, nowNt);
		beep(2, LPG_BEEP_SHORT_MS, LPG_BEEP_GAP_MS, nowNt);
		break;
	case LpgButtonEvent::None:
	default:
		break;
	}
}

static uint8_t conditionStatus(bool checked, bool met) {
	const LpgConditionStatus status = !checked ? LpgConditionStatus::NotChecked
		: met ? LpgConditionStatus::Met : LpgConditionStatus::NotMet;
	return static_cast<uint8_t>(status);
}

void LpgController::updateSwitchConditions(efitick_t nowNt) {
#if EFI_SHAFT_POSITION_INPUT
	const bool running = engine->rpmCalculator.isRunning();
#else
	const bool running = false;
#endif
	const float delay = m_warmStart ? (float)config->lpgWarmStartDelay : (float)config->lpgSwitchDelayAfterStart;
	const float rpm = Sensor::getOrZero(SensorType::Rpm);
	const auto map = Sensor::get(SensorType::Map);
	const auto tps = Sensor::get(SensorType::DriverThrottleIntent);

	lpgCondOutputs = conditionStatus(true, hasOutputs());
	lpgCondSensors = conditionStatus(true, !hasCriticalSensorFault());
	lpgCondRunning = conditionStatus(true, running);
	lpgCondStartDelay = conditionStatus(delay > 0, running && m_runningTimer.getElapsedSeconds(nowNt) >= delay);
	lpgCondReducerTemp = conditionStatus(m_hasReducerTempSensor && config->lpgMinReducerTemp != 0, m_reducerWarm);
	lpgCondCoolantTemp = conditionStatus(config->lpgMinCoolantTemp != 0, m_coolantWarm);
	lpgCondMinRpm = conditionStatus(config->lpgSwitchMinRpm > 0, rpm >= config->lpgSwitchMinRpm);
	lpgCondMaxRpm = conditionStatus(config->lpgSwitchMaxRpm > 0, rpm <= config->lpgSwitchMaxRpm);
	// a missing MAP reading does not block switching
	lpgCondMap = conditionStatus(config->lpgSwitchMaxMap > 0, !map || map.Value <= config->lpgSwitchMaxMap);
	lpgCondTps = conditionStatus(config->lpgSwitchOnlyBelowTps && config->lpgSwitchMaxTps > 0,
		tps && tps.Value <= config->lpgSwitchMaxTps);
}

LpgWaitReason LpgController::checkSwitchConditions() const {
	auto notMet = [](uint8_t status) {
		return status == static_cast<uint8_t>(LpgConditionStatus::NotMet);
	};
	if (notMet(lpgCondOutputs)) {
		return LpgWaitReason::NoOutputs;
	}
	if (notMet(lpgCondSensors)) {
		return LpgWaitReason::SensorFault;
	}
	if (notMet(lpgCondRunning) || notMet(lpgCondStartDelay)) {
		return LpgWaitReason::StartDelay;
	}
	if (notMet(lpgCondReducerTemp)) {
		return LpgWaitReason::ReducerTemp;
	}
	if (notMet(lpgCondCoolantTemp)) {
		return LpgWaitReason::CoolantTemp;
	}
	if (notMet(lpgCondMinRpm) || notMet(lpgCondMaxRpm)) {
		return LpgWaitReason::Rpm;
	}
	if (notMet(lpgCondMap)) {
		return LpgWaitReason::Map;
	}
	if (notMet(lpgCondTps)) {
		return LpgWaitReason::Tps;
	}
	return LpgWaitReason::None;
}

LpgFault LpgController::checkSafety(efitick_t nowNt, bool checkLowPressure) {
	// sensor faults are already debounced
	if (lpgPressureSensorFault) {
		return LpgFault::PressureSensor;
	}
	if (lpgMapSensorFault) {
		return LpgFault::MapSensor;
	}
	if (lpgGasTempSensorFault) {
		return LpgFault::GasTempSensor;
	}
	if (lpgReducerTempSensorFault) {
		return LpgFault::ReducerTempSensor;
	}

	const float debounce = config->lpgFaultDebounceMs;
	const bool deltaPValid = m_hasPressureSensor && std::isfinite(m_deltaP);
	if (m_lowPressure.update(checkLowPressure && deltaPValid && m_deltaP < config->lpgMinDeltaP, nowNt, debounce)) {
		return LpgFault::LowPressure;
	}
	if (m_highPressure.update(deltaPValid && m_deltaP > config->lpgMaxDeltaP, nowNt, debounce)) {
		return LpgFault::HighPressure;
	}

	// an emergency start deliberately runs on cold gas
	const bool checkTemperatures = !m_emergencyRun;
	if (m_gasTempLow.update(checkTemperatures && m_hasGasTempSensor && std::isfinite(m_gasTempC)
			&& m_gasTempC < config->lpgMinGasTempSafety, nowNt, debounce)) {
		return LpgFault::GasTempLow;
	}
	if (m_reducerTempLow.update(checkTemperatures && m_hasReducerTempSensor && std::isfinite(m_reducerTempC)
			&& m_reducerTempC < config->lpgMinReducerTempSafety, nowNt, debounce)) {
		return LpgFault::ReducerTempLow;
	}

	if (m_dutyCycleFault.update(m_dutyCycleExceeded && config->lpgDutyCycleAction == lpg_dc_action_e::FallbackToPetrol, nowNt, debounce)) {
		return LpgFault::DutyCycle;
	}

	return LpgFault::None;
}

void LpgController::updateStateMachine(efitick_t nowNt) {
#if EFI_SHAFT_POSITION_INPUT
	const bool running = engine->rpmCalculator.isRunning();
#else
	const bool running = false;
#endif
	const bool turning = isEngineTurning();

	if (running && !m_wasRunning) {
		m_runningTimer.reset(nowNt);
		const auto clt = Sensor::get(SensorType::Clt);
		m_warmStart = config->lpgWarmStartCoolantTemp != 0 && clt && clt.Value >= config->lpgWarmStartCoolantTemp;
	}
	m_wasRunning = running;
	updateSwitchConditions(nowNt);

	if (!engineConfiguration->lpgEnabled) {
		m_fault = LpgFault::None;
		m_emergencyRun = false;
		m_waitReason = LpgWaitReason::Disabled;
		if (m_state != LpgState::Off) {
			resetSequence();
		}
		setState(LpgState::Off, nowNt);
		return;
	}

	if (m_state == LpgState::EmergencyFallback) {
		// latched until a button press or a new key cycle
		m_waitReason = LpgWaitReason::Fallback;
		return;
	}

	if (m_state == LpgState::EmergencyStart) {
		m_waitReason = LpgWaitReason::None;
		if (!m_requestLpg) {
			m_emergencyRun = false;
			setState(LpgState::Off, nowNt);
			return;
		}
		if (!turning) {
			if (m_stateTimer.getElapsedSeconds(nowNt) > LPG_EMERGENCY_ARM_TIMEOUT_SEC) {
				m_emergencyRun = false;
				setState(LpgState::WaitConditions, nowNt);
			}
			return;
		}
		// pressure protection applies as soon as the engine turns, low pressure only once it runs
		const LpgFault fault = checkSafety(nowNt, running);
		if (fault != LpgFault::None) {
			enterFallback(fault, nowNt);
			return;
		}
		if (running) {
			setState(LpgState::Active, nowNt);
		}
		return;
	}

	if (!m_requestLpg) {
		// a manual switch back to petrol ramps out; faults, stop and sync loss above and below stay immediate
		const bool rampOut = config->lpgSmoothSwitchEnabled && turning
			&& (m_state == LpgState::Switching || m_state == LpgState::Active || m_state == LpgState::SwitchingToPetrol);
		if (rampOut) {
			m_waitReason = LpgWaitReason::PetrolRequested;
			if (m_state != LpgState::SwitchingToPetrol) {
				startRamp(m_effectiveShare);
				setState(LpgState::SwitchingToPetrol, nowNt);
			}
			const LpgFault fault = checkSafety(nowNt, /*checkLowPressure*/ true);
			if (fault != LpgFault::None) {
				enterFallback(fault, nowNt);
				return;
			}
			advanceRamp(+1);
			if (m_rampShare >= 1) {
				resetSequence();
				setState(LpgState::Off, nowNt);
			}
			return;
		}
		if (m_state != LpgState::Off) {
			resetSequence();
		}
		m_waitReason = LpgWaitReason::PetrolRequested;
		setState(LpgState::Off, nowNt);
		return;
	}

	if (!turning) {
		// [tag:lpg_valve_safety] no rotation or no sync: valves close in this same callback
		if (m_state != LpgState::Off && m_state != LpgState::WaitConditions) {
			resetSequence();
		}
		m_emergencyRun = false;
		m_waitReason = LpgWaitReason::EngineStopped;
		setState(LpgState::WaitConditions, nowNt);
		return;
	}

	switch (m_state) {
	case LpgState::Off:
	case LpgState::WaitConditions:
		m_waitReason = checkSwitchConditions();
		setState(m_waitReason == LpgWaitReason::None ? LpgState::ValvePriming : LpgState::WaitConditions, nowNt);
		return;
	case LpgState::ValvePriming: {
		m_waitReason = LpgWaitReason::None;
		// the no-gas check is suspended while the lines fill
		const LpgFault fault = checkSafety(nowNt, /*checkLowPressure*/ false);
		if (fault != LpgFault::None) {
			enterFallback(fault, nowNt);
			return;
		}
		const float primingEndMs = getValveLeadMs() + config->lpgPrimingDuration;
		if (m_stateTimer.getElapsedSeconds(nowNt) * 1000 >= primingEndMs) {
			if (m_hasPressureSensor && !(m_deltaP >= config->lpgMinDeltaP)) {
				enterFallback(LpgFault::PrimingPressure, nowNt);
				return;
			}
			m_switchStartRevolution = getLpgRevolutionCounter();
			if (config->lpgSmoothSwitchEnabled) {
				startRamp(1);
			}
			setState(LpgState::Switching, nowNt);
		}
		return;
	}
	case LpgState::SwitchingToPetrol:
		// LPG requested again during the ramp out: ramp back in from the current share
		m_switchStartRevolution = getLpgRevolutionCounter();
		setState(LpgState::Switching, nowNt);
		return;
	case LpgState::Switching: {
		m_waitReason = LpgWaitReason::None;
		const LpgFault fault = checkSafety(nowNt, /*checkLowPressure*/ true);
		if (fault != LpgFault::None) {
			enterFallback(fault, nowNt);
			return;
		}
		if (config->lpgSmoothSwitchEnabled) {
			if (!m_rampActive) {
				startRamp(1);
			}
			advanceRamp(-1);
			if (m_rampShare <= m_targetShare) {
				m_rampActive = false;
				setState(LpgState::Active, nowNt);
			}
			return;
		}
		m_rampActive = false;
		const uint32_t delayCycles = std::max<uint32_t>(1, config->lpgCylinderSwitchDelayCycles);
		const uint32_t lastSwitchCycle = (engineConfiguration->cylindersCount - 1) * delayCycles;
		if (getEngineCyclesSinceSwitchStart() >= lastSwitchCycle + config->lpgOverlapCycles) {
			setState(LpgState::Active, nowNt);
		}
		return;
	}
	case LpgState::Active: {
		m_waitReason = LpgWaitReason::None;
		const LpgFault fault = checkSafety(nowNt, /*checkLowPressure*/ true);
		if (fault != LpgFault::None) {
			enterFallback(fault, nowNt);
		}
		return;
	}
	default:
		return;
	}
}

void LpgController::updateCylinderModes() {
	computeCylinderModes();

	// [tag:lpg_debug_cylinder] selected cylinders stay on petrol, fuel split and ignition follow the mode
	for (size_t i = 0; i < engineConfiguration->cylindersCount; i++) {
		if (config->lpgDebugCylinderFuel[i] == lpg_cylinder_fuel_e::Petrol) {
			m_cylinderMode[i] = LpgCylinderMode::Petrol;
		}
	}
}

void LpgController::computeCylinderModes() {
	const size_t cylinders = engineConfiguration->cylindersCount;

	const bool allBlending = m_state == LpgState::Active || m_state == LpgState::SwitchingToPetrol
		|| (m_state == LpgState::Switching && m_rampActive)
		|| (m_state == LpgState::EmergencyStart && isEngineTurning());
	if (allBlending) {
		for (size_t i = 0; i < MAX_CYLINDER_COUNT; i++) {
			m_cylinderMode[i] = i < cylinders ? LpgCylinderMode::Lpg : LpgCylinderMode::Petrol;
		}
		return;
	}

	if (m_state != LpgState::Switching) {
		for (auto& mode : m_cylinderMode) {
			mode = LpgCylinderMode::Petrol;
		}
		return;
	}

	// one cylinder at a time in firing order
	const uint32_t cycles = getEngineCyclesSinceSwitchStart();
	const uint32_t delayCycles = std::max<uint32_t>(1, config->lpgCylinderSwitchDelayCycles);
	const uint32_t overlapCycles = config->lpgOverlapCycles;
	for (size_t index = 0; index < cylinders; index++) {
		const size_t cylinder = getCylinderNumberAtIndex(index);
		const uint32_t switchCycle = index * delayCycles;
		if (cycles < switchCycle) {
			m_cylinderMode[cylinder] = LpgCylinderMode::Petrol;
		} else if (cycles < switchCycle + overlapCycles) {
			m_cylinderMode[cylinder] = LpgCylinderMode::Overlap;
		} else {
			m_cylinderMode[cylinder] = LpgCylinderMode::Lpg;
		}
	}
}

void LpgController::updateOutputs(efitick_t nowNt) {
	const bool enabled = engineConfiguration->lpgEnabled;
	const bool turning = isEngineTurning();

	bool valveCommand = false;
	if (enabled) {
		switch (m_state) {
		case LpgState::ValvePriming:
		case LpgState::Switching:
		case LpgState::Active:
		case LpgState::SwitchingToPetrol:
			valveCommand = turning;
			break;
		case LpgState::EmergencyStart:
			// prime once when armed with the engine stopped, then stay open while turning
			valveCommand = turning || m_stateTimer.getElapsedSeconds(nowNt) * 1000 < getValveLeadMs() + config->lpgPrimingDuration;
			break;
		default:
			valveCommand = false;
			break;
		}
	}

	if (valveCommand && !m_valveCommand) {
		m_valveCommandTimer.reset(nowNt);
	}
	m_valveCommand = valveCommand;

	lpgTankValveOpen = valveCommand;
	lpgValveOpen = valveCommand && m_valveCommandTimer.getElapsedSeconds(nowNt) * 1000 >= getValveLeadMs();

	const uint32_t nowMs = (uint32_t)US2MS(NT2US(nowNt));
	const bool slowBlink = (nowMs / LPG_SLOW_BLINK_HALF_PERIOD_MS) % 2 == 0;
	const bool fastBlink = (nowMs / LPG_FAST_BLINK_HALF_PERIOD_MS) % 2 == 0;
	bool led = false;
	if (enabled) {
		if (m_state == LpgState::EmergencyFallback || hasCriticalSensorFault()) {
			led = fastBlink;
		} else if (m_state == LpgState::Active) {
			led = true;
		} else if (m_state == LpgState::WaitConditions || m_state == LpgState::ValvePriming
				|| m_state == LpgState::Switching || m_state == LpgState::EmergencyStart
				|| m_state == LpgState::SwitchingToPetrol) {
			led = slowBlink;
		}
	}
	lpgLedOn = led;

	if (m_beepsRemaining > 0) {
		const float elapsedMs = m_beepTimer.getElapsedSeconds(nowNt) * 1000;
		if (m_beepOn) {
			if (elapsedMs >= m_beepOnMs) {
				m_beepOn = false;
				m_beepsRemaining--;
				m_beepTimer.reset(nowNt);
			}
		} else if (elapsedMs >= m_beepOffMs) {
			m_beepOn = true;
			m_beepTimer.reset(nowNt);
		}
	}
	lpgBuzzerOn = enabled && m_beepOn && m_beepsRemaining > 0;

	setLpgOutput(enginePins.lpgTankValve, lpgTankValveOpen);
	setLpgOutput(enginePins.lpgValve, lpgValveOpen);
	setLpgOutput(enginePins.lpgLed, lpgLedOn);
	setLpgOutput(enginePins.lpgBuzzer, lpgBuzzerOn);
}

void LpgController::updateFuelPump(efitick_t nowNt) {
	// a ramp or a blend needs petrol at once, so only settled pure LPG counts
	const bool petrolUnused = engineConfiguration->lpgEnabled && config->lpgFuelPumpOffOnLpg && m_petrolUnused
		&& !m_rampActive && (m_state == LpgState::Active || m_state == LpgState::EmergencyStart);
	if (!petrolUnused) {
		m_petrolUsedTimer.reset(nowNt);
	}
	const bool offAllowed = petrolUnused && m_petrolUsedTimer.getElapsedSeconds(nowNt) >= config->lpgFuelPumpOffDelay;

	const float restartPressure = config->lpgFuelPumpRestartPressure;
	if (!offAllowed || restartPressure <= 0 || !Sensor::hasSensor(SensorType::FuelPressureLow)) {
		m_fuelPumpPressureRestart = false;
	} else {
		const auto pressure = Sensor::get(SensorType::FuelPressureLow);
		if (!pressure) {
			// a configured but broken sensor cannot prove the rail pressure
			m_fuelPumpPressureRestart = true;
		} else if (pressure.Value < restartPressure) {
			m_fuelPumpPressureRestart = true;
		} else if (pressure.Value >= restartPressure + config->lpgFuelPumpPressureHysteresis) {
			m_fuelPumpPressureRestart = false;
		}
	}

	m_fuelPumpOff = offAllowed && !m_fuelPumpPressureRestart;
	lpgFuelPumpOff = m_fuelPumpOff;
	lpgFuelPumpPressureRestart = m_fuelPumpPressureRestart;
}

void LpgController::publish(efitick_t nowNt) {
	lpgRequested = m_requestLpg;
	lpgEmergencyStart = m_emergencyRun;
	lpgState = static_cast<uint8_t>(m_state);
	lpgWaitReason = static_cast<uint8_t>(m_waitReason);
	lpgFaultReason = static_cast<uint8_t>(m_fault);
	lpgConditionsMet = m_waitReason == LpgWaitReason::None;
	lpgSwitchPressed = m_button.isPressed();
	lpgAnyCylinderOnLpg = isLpgInjectionActive();

	uint8_t switched = 0;
	for (size_t i = 0; i < engineConfiguration->cylindersCount; i++) {
		if (m_cylinderMode[i] != LpgCylinderMode::Petrol) {
			switched++;
		}
	}
	lpgSwitchedCylinders = switched;

	auto finiteOrZero = [](float value) {
		return std::isfinite(value) ? value : 0.0f;
	};
	lpgGasPressure = finiteOrZero(m_gasPressureAbs);
	lpgManifoldPressure = finiteOrZero(m_manifoldPressure);
	lpgDeltaP = finiteOrZero(m_deltaP);
	lpgGasTemp = finiteOrZero(m_gasTempC);
	lpgReducerTemp = finiteOrZero(m_reducerTempC);
	lpgTankLevel = finiteOrZero(m_tankLevelFiltered);
	lpgFuelFraction = m_fuelFraction;
	lpgTransitionActive = m_rampActive;
	lpgRampPetrolSharePct = m_rampActive ? 100 * m_rampShare : 0;
	lpgBlendOverrideActive = config->lpgBlendOverrideEnable;
	bool debugCylinder = false;
	for (size_t i = 0; i < engineConfiguration->cylindersCount; i++) {
		debugCylinder |= config->lpgDebugCylinderFuel[i] == lpg_cylinder_fuel_e::Petrol;
	}
	lpgDebugCylinderPetrol = debugCylinder;
	lpgLtftLearning = m_ltft.isLearning();
	lpgTimeSinceStart = m_wasRunning ? std::min(6000.0f, m_runningTimer.getElapsedSeconds(nowNt)) : 0;
	lpgStateTime = std::min(6000.0f, m_stateTimer.getElapsedSeconds(nowNt));
}

bool LpgController::isLpgInjectionActive() const {
	if (!engineConfiguration->lpgEnabled) {
		return false;
	}
	return m_state == LpgState::Switching || m_state == LpgState::Active || m_state == LpgState::SwitchingToPetrol
		|| (m_state == LpgState::EmergencyStart && isEngineTurning());
}

LpgCylinderMode LpgController::getCylinderMode(size_t cylinderNumber) const {
	return cylinderNumber < MAX_CYLINDER_COUNT ? m_cylinderMode[cylinderNumber] : LpgCylinderMode::Petrol;
}

float LpgController::getCylinderPetrolShare(size_t cylinderNumber) const {
	return cylinderNumber < MAX_CYLINDER_COUNT ? m_cylinderPetrolShare[cylinderNumber] : 1;
}

float LpgController::getCylinderLpgFraction(size_t cylinderNumber) const {
	return cylinderNumber < MAX_CYLINDER_COUNT ? m_cylinderLpgFraction[cylinderNumber] : 0;
}

float LpgController::getCylinderLpgMass(size_t cylinderNumber) const {
	return cylinderNumber < MAX_CYLINDER_COUNT ? m_cylinderLpgMass[cylinderNumber] : 0;
}

float LpgController::getLpgInjectionDuration(float massGrams) const {
	return m_injector.getInjectionDuration(massGrams, Sensor::getOrZero(SensorType::Rpm));
}

angle_t LpgController::getInjectionTimingOffset() const {
	return config->lpgInjectionTimingOffset;
}

bool LpgController::allowPetrolLtftLearning() const {
	// mixed exhaust would teach the petrol trims the LPG error
	return !isLpgInjectionActive() || (m_allPetrol && !m_rampActive);
}

bool LpgController::canRunBenchTest() const {
#if EFI_SHAFT_POSITION_INPUT
	return engine->rpmCalculator.isStopped();
#else
	return true;
#endif
}

float LpgController::getBaseIgnitionAdvance(float petrolAdvance, float rpm, float ignitionLoad) const {
	const float fraction = std::isfinite(m_ignitionFractionOverride) ? m_ignitionFractionOverride : m_fuelFraction;
	if (!config->lpgUseIgnitionTable || !(fraction > 0)) {
		return petrolAdvance;
	}
	const float lpgAdvance = interpolate3d(
		config->lpgIgnitionTable,
		config->ignitionLoadBins, ignitionLoad,
		config->ignitionRpmBins, rpm
	);
	return petrolAdvance + (lpgAdvance - petrolAdvance) * fraction;
}

float LpgController::getTargetLambda(float petrolLambda, float rpm, float lambdaLoad) const {
	if (!config->lpgUseLambdaTable || !(m_fuelFraction > 0)) {
		return petrolLambda;
	}
	const float lpgLambda = interpolate3d(
		config->lpgLambdaTable,
		config->lambdaLoadBins, lambdaLoad,
		config->lambdaRpmBins, rpm
	);
	return petrolLambda + (lpgLambda - petrolLambda) * m_fuelFraction;
}

float LpgController::updateFueling(float rpm, float fuelLoad, const InjectionMassComponents& parts,
		float luaFuelMult, float luaFuelAdd, const ClosedLoopFuelResult& stft) {
#if EFI_ENGINE_CONTROL
	auto& state = engine->engineState;
	const size_t cylinders = engineConfiguration->cylindersCount;

	if (!isLpgInjectionActive()) {
		for (size_t cylinder = 0; cylinder < MAX_CYLINDER_COUNT; cylinder++) {
			m_cylinderLpgMass[cylinder] = 0;
			m_cylinderPetrolShare[cylinder] = 1;
			m_cylinderLpgFraction[cylinder] = 0;
			m_cylinderAlternating[cylinder] = false;
		}
		m_fuelFraction = 0;
		m_schedulingDuration = 0;
		m_dutyCycleExceeded = false;
		m_targetShare = 0;
		m_effectiveShare = 1;
		m_allPetrol = true;
		m_petrolUnused = false;
		m_activeBlendMode = LpgActiveBlendMode::PurePetrol;
		lpgBlending = false;
		lpgDutyCycleLimited = false;
		lpgPulseWidth = 0;
		lpgBasePulseWidth = 0;
		lpgPetrolPulseWidth = 0;
		lpgDutyCycle = 0;
		lpgInjectionMass = 0;
		lpgTargetPetrolSharePct = 100;
		lpgEffectivePetrolSharePct = 100;
		lpgPressureAdderPct = 0;
		lpgDcRescueSharePct = 0;
		lpgActiveBlendMode = static_cast<uint8_t>(m_activeBlendMode);
		lpgFuelFlowGs = 0;
		lpgPetrolBlendFlowGs = 0;
		m_ltft.learn(stft, rpm, fuelLoad, false);
		return 1;
	}

	m_injector.prepare(m_hasPressureSensor ? m_deltaP : NAN, m_gasTempC,
		Sensor::get(SensorType::BatteryVoltage).value_or(VBAT_FALLBACK_VALUE));

	// petrol and LPG share the target lambda, so the dose scales with the stoichiometric ratios
	const float petrolStoich = engine->fuelComputer.stoichiometricRatio;
	const float lpgStoich = config->lpgStoichRatio;
	float massRatio = (petrolStoich > 0 && lpgStoich > 0) ? petrolStoich / lpgStoich : 0;
	if (config->lpgUseVeTable) {
		const float petrolVe = state.currentVe;
		const float lpgVe = interpolate3d(
			config->lpgVeTable,
			config->veLoadBins, state.veTableYAxis,
			config->veRpmBins, rpm
		);
		if (petrolVe > 0) {
			massRatio *= lpgVe / petrolVe;
		}
	}
	lpgMassRatio = massRatio;

	// LPG injectors always fire once per cycle on their own cylinder, independent of the petrol injection mode
	const float durationMultiplier = parts.durationMultiplier > 0 ? parts.durationMultiplier : 1;
	float cycleMass = parts.cycleFuelMass;
	if (parts.isCranking) {
		cycleMass *= config->lpgCrankingMultiplier;
	}
	const float accelCycleMass = parts.accelFuelMass / durationMultiplier * config->lpgAeMultiplier;
	float lpgUntrimmed = ((cycleMass + accelCycleMass) * luaFuelMult + luaFuelAdd / durationMultiplier) * massRatio;
	if (!(lpgUntrimmed > 0)) {
		lpgUntrimmed = 0;
	}

	const float cycleMs = getEngineCycleDuration(rpm);

	// petrol share request: map on the petrol VE axes plus the gas pressure adder, or the tuning override
	const bool blendingState = m_state == LpgState::Active || m_state == LpgState::Switching
		|| m_state == LpgState::SwitchingToPetrol;
	const float pressureAdder = getPressurePetrolAdder();
	float requestedShare = 0;
	if (blendingState) {
		if (config->lpgBlendOverrideEnable) {
			requestedShare = 0.01f * config->lpgBlendOverridePct;
		} else {
			requestedShare = 0.01f * interpolate3d(
				config->lpgPetrolShareTable,
				config->veLoadBins, state.veTableYAxis,
				config->veRpmBins, rpm
			) + pressureAdder;
		}
	}
	requestedShare = clampF(0, requestedShare, 1);

	// full doses of each cylinder before the split
	const float knockTrim = engine->module<KnockController>()->getFuelTrimMultiplier();
	float lpgFull[MAX_CYLINDER_COUNT] = {};
	float petrolFull[MAX_CYLINDER_COUNT] = {};
	float maxLpgFull = 0;
	for (size_t cylinder = 0; cylinder < cylinders; cylinder++) {
		size_t bank = engineConfiguration->cylinderBankSelect[cylinder];
		if (bank >= FT_BANK_COUNT) {
			bank = 0;
		}
		const float cylinderTrim = 1 + 0.01f * config->lpgCylinderTrim[cylinder];
		const float trim = stft.banks[bank] * m_ltft.getCorrection(bank, rpm, fuelLoad) * cylinderTrim * knockTrim;
		lpgFull[cylinder] = lpgUntrimmed * trim;
		petrolFull[cylinder] = state.injectionMass[cylinder];
		maxLpgFull = std::max(maxLpgFull, lpgFull[cylinder]);
	}

	// proportional duty cycle rescue: only as much petrol as keeps the LPG pulse within the limit
	float dcRequiredShare = 0;
	if (config->lpgDutyCycleAction == lpg_dc_action_e::AddPetrol && config->lpgMaxDutyCycle > 0
			&& cycleMs > 0 && maxLpgFull > 0) {
		dcRequiredShare = 1 - getMaxLpgFractionForDuty(maxLpgFull, rpm, cycleMs);
	}
	// whole-cycle LPG pulses cannot get shorter, a duty cycle limited point always blends simultaneously
	const bool dcLimited = dcRequiredShare > 0;
	const float dcRescue = std::max(0.0f, dcRequiredShare - requestedShare);
	m_targetShare = clampF(0, requestedShare + dcRescue, 1);
	m_effectiveShare = m_rampActive ? std::max(m_targetShare, m_rampShare) : m_targetShare;

	refreshSlotMap();
	const bool sequentialPetrol = getCurrentInjectionMode() == IM_SEQUENTIAL;
	const bool configAlternating = config->lpgBlendMode == lpg_blend_mode_e::Alternating;
	const bool autoAlternating = config->lpgBelowMinPwStrategy == lpg_min_pw_strategy_e::AutoAlternating;
	const float minPetrolBlendPw = config->lpgMinPetrolBlendPw;
	float maxPetrolFactor = 0;
	float lpgFractionSum = 0;
	float petrolMassPerCycle = 0;
	float lpgMassPerCycle = 0;
	bool blending = false;
	bool anyPetrol = false;
	bool anyLpg = false;
	bool anySimultaneous = false;
	bool anyAlternating = false;
	bool anyAutoAlternating = false;
	bool pureLpg = true;
	size_t referenceCylinder = 0;
	float referenceMass = -1;

	for (size_t cylinder = 0; cylinder < cylinders; cylinder++) {
		const LpgCylinderMode mode = m_cylinderMode[cylinder];
		float share = mode == LpgCylinderMode::Lpg ? m_effectiveShare : 1;
		bool alternating = false;
		bool belowMinPulse = false;
		if (mode == LpgCylinderMode::Lpg && share > 0 && share < 1) {
			if (configAlternating && sequentialPetrol && !dcLimited) {
				alternating = true;
			} else if (!dcLimited) {
				// a petrol pulse in the injector's non-linear region is worse than none
				const float petrolPw = engine->module<InjectorModelPrimary>()->getInjectionDuration(petrolFull[cylinder] * share);
				if (petrolPw < minPetrolBlendPw) {
					if (autoAlternating && sequentialPetrol) {
						alternating = true;
						belowMinPulse = true;
					} else {
						share = 0;
					}
				}
			}
		}

		// factors per pulse and average shares of the full doses per cycle
		float petrolFactor = 1;
		float lpgFactor = 0;
		float petrolAverage = 1;
		float lpgAverage = 0;
		float lpgFraction = 0;
		switch (mode) {
		case LpgCylinderMode::Overlap:
			lpgFactor = 1;
			lpgAverage = 1;
			break;
		case LpgCylinderMode::Lpg:
			if (alternating) {
				// [tag:lpg_alternating_blend] the injection events pick one full dose per charge
				lpgFactor = 1;
			} else {
				petrolFactor = share;
				lpgFactor = 1 - share;
			}
			petrolAverage = share;
			lpgAverage = 1 - share;
			lpgFraction = 1 - share;
			break;
		case LpgCylinderMode::Petrol:
		default:
			break;
		}

		m_cylinderPetrolShare[cylinder] = share;
		m_cylinderAlternating[cylinder] = alternating;
		m_cylinderLpgFraction[cylinder] = lpgFraction;
		m_cylinderLpgMass[cylinder] = lpgFull[cylinder] * lpgFactor;
		state.injectionMass[cylinder] = petrolFull[cylinder] * petrolFactor;

		maxPetrolFactor = std::max(maxPetrolFactor, petrolFactor);
		lpgFractionSum += lpgFraction;
		petrolMassPerCycle += petrolFull[cylinder] * petrolAverage;
		lpgMassPerCycle += lpgFull[cylinder] * lpgAverage;
		anyPetrol |= petrolAverage > 0;
		anyLpg |= lpgAverage > 0;
		pureLpg &= mode == LpgCylinderMode::Lpg && share <= 0;
		if (mode == LpgCylinderMode::Overlap || (mode == LpgCylinderMode::Lpg && share > 0 && share < 1)) {
			blending = true;
			if (belowMinPulse) {
				anyAutoAlternating = true;
			} else if (alternating) {
				anyAlternating = true;
			} else {
				anySimultaneous = true;
			}
		}
		if (m_cylinderLpgMass[cylinder] > referenceMass) {
			referenceMass = m_cylinderLpgMass[cylinder];
			referenceCylinder = cylinder;
		}
	}
	for (size_t cylinder = cylinders; cylinder < MAX_CYLINDER_COUNT; cylinder++) {
		m_cylinderLpgMass[cylinder] = 0;
		m_cylinderAlternating[cylinder] = false;
	}

	m_fuelFraction = cylinders > 0 ? lpgFractionSum / cylinders : 0;
	m_allPetrol = !anyLpg;
	m_petrolUnused = pureLpg;
	if (anyAutoAlternating) {
		m_activeBlendMode = LpgActiveBlendMode::AutoAlternating;
	} else if (anyAlternating) {
		m_activeBlendMode = LpgActiveBlendMode::Alternating;
	} else if (anySimultaneous || (anyPetrol && anyLpg)) {
		m_activeBlendMode = LpgActiveBlendMode::Simultaneous;
	} else {
		m_activeBlendMode = anyLpg ? LpgActiveBlendMode::PureLpg : LpgActiveBlendMode::PurePetrol;
	}
	lpgBlending = blending;

	const LpgPulse pulse = m_injector.computePulse(m_cylinderLpgMass[referenceCylinder], rpm);
	const float dutyCycle = cycleMs > 0 ? 100 * pulse.total / cycleMs : 0;
	m_dutyCycleExceeded = config->lpgMaxDutyCycle > 0 && dutyCycle > config->lpgMaxDutyCycle;
	if (m_dutyCycleExceeded && config->lpgDutyCycleAction == lpg_dc_action_e::WarnOnly) {
		warning(ObdCode::CUSTOM_TOO_LONG_FUEL_INJECTION, "LPG duty cycle %.1f", dutyCycle);
	}

	m_schedulingDuration = pulse.total;
	lpgPulseWidth = pulse.total;
	lpgBasePulseWidth = pulse.basePw;
	lpgPwCorrection = pulse.pwCorrection;
	lpgPressureTempCorrection = m_injector.getPressureTempCorrection();
	lpgFlowRatio = m_injector.getFlowRatio();
	lpgDeadTime = m_injector.getDeadTime();
	lpgInjectionMass = m_cylinderLpgMass[referenceCylinder] * 1000;
	lpgDutyCycle = dutyCycle;
	lpgDutyCycleLimited = dcLimited;
	lpgTargetPetrolSharePct = 100 * m_targetShare;
	lpgEffectivePetrolSharePct = 100 * m_effectiveShare;
	lpgPressureAdderPct = 100 * clampF(0, pressureAdder, 1);
	lpgDcRescueSharePct = 100 * dcRescue;
	lpgActiveBlendMode = static_cast<uint8_t>(m_activeBlendMode);
	const float cyclesPerSecond = cycleMs > 0 ? 1000 / cycleMs : 0;
	lpgFuelFlowGs = lpgMassPerCycle * cyclesPerSecond;
	lpgPetrolBlendFlowGs = petrolMassPerCycle * cyclesPerSecond;
	lpgPetrolPulseWidth = engine->module<InjectorModelPrimary>()->getInjectionDuration(state.injectionMass[referenceCylinder]);
	lpgLtftCorrection = m_ltft.getCorrection(0, rpm, fuelLoad);

	// learn only on settled, pure LPG operation: mixed exhaust or a ramp would bias the trims
	m_ltft.learn(stft, rpm, fuelLoad, m_state == LpgState::Active && !m_rampActive && pureLpg && !parts.isCranking);

	return maxPetrolFactor;
#else
	UNUSED(rpm);
	UNUSED(fuelLoad);
	UNUSED(parts);
	UNUSED(luaFuelMult);
	UNUSED(luaFuelAdd);
	UNUSED(stft);
	return 1;
#endif // EFI_ENGINE_CONTROL
}
