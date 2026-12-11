/**
 * @file lpg_controller.h
 * @brief Sequential LPG (gas) injection: driver selector, switching state machine, valves,
 * signalling, gas sensors post-processing and the LPG dose split.
 *
 * See docs/AI/lpg_system.md
 */

#pragma once

#include "engine_module.h"
#include "lpg_state_generated.h"
#include "lpg_math.h"
#include "lpg_ltft.h"
#include <rusefi/timer.h>
#include <cmath>

struct InjectionMassComponents;

// published as lpgState
enum class LpgState : uint8_t {
	Off = 0,
	WaitConditions = 1,
	ValvePriming = 2,
	Switching = 3,
	Active = 4,
	EmergencyFallback = 5,
	EmergencyStart = 6,
	// smooth ramp back to petrol, valves close once the petrol share reaches 100%
	SwitchingToPetrol = 7,
};

// published as lpgFaultReason, latched by EmergencyFallback
enum class LpgFault : uint8_t {
	None = 0,
	LowPressure = 1,
	HighPressure = 2,
	GasTempLow = 3,
	ReducerTempLow = 4,
	PressureSensor = 5,
	GasTempSensor = 6,
	ReducerTempSensor = 7,
	MapSensor = 8,
	DutyCycle = 9,
	PrimingPressure = 10,
};

// published as lpgWaitReason: why LPG is requested but not injected
enum class LpgWaitReason : uint8_t {
	None = 0,
	Disabled = 1,
	PetrolRequested = 2,
	EngineStopped = 3,
	StartDelay = 4,
	ReducerTemp = 5,
	CoolantTemp = 6,
	Rpm = 7,
	Map = 8,
	Tps = 9,
	SensorFault = 10,
	Fallback = 11,
	NoOutputs = 12,
};

// published as lpgCond*, one per switching condition
enum class LpgConditionStatus : uint8_t {
	NotMet = 0,
	Met = 1,
	// threshold set to 0
	NotChecked = 2,
};

enum class LpgCylinderMode : uint8_t {
	Petrol,
	// freshly switched cylinder, both fuels for lpgOverlapCycles
	Overlap,
	Lpg,
};

// published as lpgActiveBlendMode
enum class LpgActiveBlendMode : uint8_t {
	PurePetrol = 0,
	PureLpg = 1,
	Alternating = 2,
	Simultaneous = 3,
	// simultaneous mode whose petrol pulse would be too short, delivered as whole petrol cycles
	AutoAlternating = 4,
};

class LpgController : public EngineModule, public lpg_state_s {
public:
	void setDefaultConfiguration() override;
	void onConfigurationChange(engine_configuration_s const* previous) override;
	void onFastCallback() override;
	void onIgnitionStateChanged(bool ignitionOn) override;
	void onEngineStop() override;

	void init();

	/**
	 * Splits the trimmed petrol masses in engineState.injectionMass[] into petrol and LPG parts.
	 * Called by EngineState::periodicFastCallback() once the petrol masses are known.
	 * @return highest remaining petrol fraction, used to rescale the petrol scheduling duration
	 */
	float updateFueling(float rpm, float fuelLoad, const InjectionMassComponents& parts,
		float luaFuelMult, float luaFuelAdd, const ClosedLoopFuelResult& stft);

	// grams for the next LPG pulse of this cylinder, 0 when the cylinder is on petrol
	float getCylinderLpgMass(size_t cylinderNumber) const;
	// petrol share of this cylinder's fuel, 0..1
	float getCylinderPetrolShare(size_t cylinderNumber) const;
	// LPG share of this cylinder's fuel used for ignition blending, 0..1
	float getCylinderLpgFraction(size_t cylinderNumber) const;
	float getLpgInjectionDuration(float massGrams) const;
	float getLpgSchedulingDuration() const {
		return m_schedulingDuration;
	}
	angle_t getInjectionTimingOffset() const;
	bool isLpgInjectionActive() const;

	// share of the engine fuel delivered as LPG, 0..1
	float getLpgFuelFraction() const {
		return m_fuelFraction;
	}
	float getBaseIgnitionAdvance(float petrolAdvance, float rpm, float ignitionLoad) const;
	float getTargetLambda(float petrolLambda, float rpm, float lambdaLoad) const;
	bool allowPetrolLtftLearning() const;

	// [tag:lpg_fuel_pump] true while the petrol pump may stay off
	bool isFuelPumpHeldOff() const {
		return m_fuelPumpOff;
	}

	// petrol shares 0..1
	float getTargetPetrolShare() const {
		return m_targetShare;
	}
	float getEffectivePetrolShare() const {
		return m_effectiveShare;
	}
	bool isTransitionActive() const {
		return m_rampActive;
	}
	float getRampPetrolShare() const {
		return m_rampShare;
	}
	LpgActiveBlendMode getActiveBlendMode() const {
		return m_activeBlendMode;
	}

	// [tag:lpg_alternating_blend] whole-cycle fuel selection of one cylinder
	bool isCylinderAlternating(size_t cylinderNumber) const;
	// decision for the next charge, taken when its spark is planned; true = petrol
	bool takeSparkFuelDecision(size_t cylinderNumber);
	// the first injection event of a charge (leader) consumes the spark decision or decides itself
	bool takeInjectionFuelDecision(size_t cylinderNumber, bool leader);

	// [tag:lpg_cylinder_ignition] per cylinder timing on the petrol and the LPG ignition table
	bool wantsPerCylinderTiming() const;
	// NAN restores the fuel fraction, see getBaseIgnitionAdvance()
	void setIgnitionFractionOverride(float lpgFraction) {
		m_ignitionFractionOverride = lpgFraction;
	}
	void setCylinderSparkAdvance(size_t cylinderNumber, angle_t petrolAdvance, angle_t lpgAdvance);
	angle_t getCylinderSparkAdvance(size_t cylinderNumber, bool petrol) const;
	// advance of the charge being planned: picks the table of the fuel this cylinder gets in alternating mode
	angle_t getSparkAdvance(size_t cylinderNumber, angle_t blendedAdvance);

	LpgState getState() const {
		return m_state;
	}
	LpgFault getFault() const {
		return m_fault;
	}
	LpgCylinderMode getCylinderMode(size_t cylinderNumber) const;
	bool isDriverRequestingLpg() const {
		return m_requestLpg;
	}

	LpgLtft& getLtft() {
		return m_ltft;
	}

	// bench helpers, only allowed with the engine stopped
	bool canRunBenchTest() const;

#if EFI_UNIT_TEST
	// replaces the crank revolution counter used to sequence cylinder switching
	void setRevolutionCounterForUnitTest(uint32_t revolutions) {
		m_testRevolutionCounter = revolutions;
		m_useTestRevolutionCounter = true;
	}
#endif

private:
	void updateSensors(efitick_t nowNt);
	void updateButton(efitick_t nowNt);
	void updateStateMachine(efitick_t nowNt);
	void updateCylinderModes();
	void computeCylinderModes();
	void updateOutputs(efitick_t nowNt);
	void updateFuelPump(efitick_t nowNt);
	void publish(efitick_t nowNt);

	void setState(LpgState state, efitick_t nowNt);
	void enterFallback(LpgFault fault, efitick_t nowNt);
	void setRequest(bool requestLpg);
	void restoreRequest();
	void resetSequence();
	void beep(uint8_t count, uint16_t onMs, uint16_t offMs, efitick_t nowNt);

	LpgWaitReason checkSwitchConditions() const;
	void updateSwitchConditions(efitick_t nowNt);
	LpgFault checkSafety(efitick_t nowNt, bool checkLowPressure);
	bool hasOutputs() const;
	bool hasCriticalSensorFault() const;
	bool isEngineTurning() const;
	float getValveLeadMs() const;
	uint32_t getLpgRevolutionCounter() const;
	uint32_t getEngineCyclesSinceSwitchStart() const;
	void startRamp(float petrolShare);
	// moves the ramp towards 100% (+1) or 0% (-1) petrol by the engine cycles since the last call
	void advanceRamp(float direction);
	float getPressurePetrolAdder() const;
	float getMaxLpgFractionForDuty(float fullMass, float rpm, float cycleMs) const;
	void resetBlendDecisions();
	void refreshSlotMap();
	bool stepBlend(size_t cylinderNumber);

	LpgState m_state = LpgState::Off;
	LpgFault m_fault = LpgFault::None;
	LpgWaitReason m_waitReason = LpgWaitReason::Disabled;
	bool m_requestLpg = false;
	bool m_emergencyRun = false;
	bool m_wasRunning = false;
	bool m_warmStart = false;
	bool m_reducerWarm = false;
	bool m_coolantWarm = false;
	bool m_valveCommand = false;
	bool m_dutyCycleExceeded = false;

	Timer m_stateTimer;
	Timer m_runningTimer;
	Timer m_valveCommandTimer;
	Timer m_tankFilterTimer;
	uint32_t m_switchStartRevolution = 0;

	LpgButton m_button;
	LpgFaultDebounce m_pressureSensorFault;
	LpgFaultDebounce m_mapSensorFault;
	LpgFaultDebounce m_gasTempSensorFault;
	LpgFaultDebounce m_reducerTempSensorFault;
	LpgFaultDebounce m_lowPressure;
	LpgFaultDebounce m_highPressure;
	LpgFaultDebounce m_gasTempLow;
	LpgFaultDebounce m_reducerTempLow;
	LpgFaultDebounce m_dutyCycleFault;

	// sensor values, NAN when not available
	float m_gasPressureAbs = NAN;
	float m_manifoldPressure = NAN;
	float m_deltaP = NAN;
	float m_gasTempC = NAN;
	float m_reducerTempC = NAN;
	float m_tankLevelFiltered = NAN;
	bool m_hasPressureSensor = false;
	bool m_hasGasTempSensor = false;
	bool m_hasReducerTempSensor = false;

	LpgCylinderMode m_cylinderMode[MAX_CYLINDER_COUNT] = {};
	float m_cylinderLpgMass[MAX_CYLINDER_COUNT] = {};
	float m_cylinderPetrolShare[MAX_CYLINDER_COUNT] = {};
	float m_cylinderLpgFraction[MAX_CYLINDER_COUNT] = {};
	bool m_cylinderAlternating[MAX_CYLINDER_COUNT] = {};
	float m_fuelFraction = 0;
	float m_schedulingDuration = 0;

	float m_targetShare = 0;
	float m_effectiveShare = 1;
	bool m_allPetrol = true;
	// no petrol pulse in the last fueling update
	bool m_petrolUnused = false;
	bool m_fuelPumpOff = false;
	bool m_fuelPumpPressureRestart = false;
	Timer m_petrolUsedTimer;
	LpgActiveBlendMode m_activeBlendMode = LpgActiveBlendMode::PurePetrol;

	bool m_rampActive = false;
	float m_rampShare = 1;
	uint32_t m_rampLastRevolution = 0;

	LpgSigmaDelta m_blend;
	uint8_t m_slotOfCylinder[MAX_CYLINDER_COUNT] = {};
	bool m_decisionPending[MAX_CYLINDER_COUNT] = {};
	bool m_pendingPetrol[MAX_CYLINDER_COUNT] = {};
	bool m_chargePetrol[MAX_CYLINDER_COUNT] = {};

	float m_ignitionFractionOverride = NAN;
	angle_t m_sparkAdvancePetrol[MAX_CYLINDER_COUNT] = {};
	angle_t m_sparkAdvanceLpg[MAX_CYLINDER_COUNT] = {};
	bool m_sparkAdvanceValid = false;

	LpgInjectorModel m_injector;
	LpgLtft m_ltft;

	uint8_t m_beepsRemaining = 0;
	bool m_beepOn = false;
	uint16_t m_beepOnMs = 0;
	uint16_t m_beepOffMs = 0;
	Timer m_beepTimer;

#if EFI_UNIT_TEST
	bool m_useTestRevolutionCounter = false;
	uint32_t m_testRevolutionCounter = 0;
#endif
};

void initLpg();
// applies LPG calibration defaults to tunes that predate the LPG feature, returns true if anything changed
bool lpgApplyDefaultsOrFix();
void setLpgDefaultConfiguration();
