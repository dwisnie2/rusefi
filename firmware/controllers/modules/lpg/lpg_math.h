/**
 * @file lpg_math.h
 * @brief Pure LPG building blocks: selector button, fault debounce and the gas injector model.
 */

#pragma once

#include <rusefi/timer.h>

enum class LpgButtonEvent : uint8_t {
	None,
	// short press (released before the emergency hold time)
	Toggle,
	// held for the emergency hold time while the engine is stopped
	EmergencyStart,
};

/**
 * Debounced momentary push button. A press toggles on release so that holding the button
 * never produces more than one event; a long hold with the engine stopped arms the emergency start instead.
 */
class LpgButton {
public:
	LpgButtonEvent update(bool rawPressed, bool engineStopped, efitick_t nowNt, float debounceMs, float emergencyHoldSec);
	bool isPressed() const {
		return m_stable;
	}
	void reset();

private:
	bool m_stable = false;
	bool m_candidate = false;
	bool m_longPressHandled = false;
	Timer m_candidateTimer;
	Timer m_pressedTimer;
};

/**
 * Reports a condition only after it has been continuously present for the debounce time.
 */
class LpgFaultDebounce {
public:
	bool update(bool condition, efitick_t nowNt, float debounceMs);
	bool isActive() const {
		return m_active;
	}
	void reset();

private:
	bool m_pending = false;
	bool m_active = false;
	Timer m_since;
};

struct LpgPulse {
	// mass / flow without dead time, ms
	float basePw = 0;
	float pwCorrection = 1;
	float pressureTempCorrection = 1;
	float shortPulseAdder = 0;
	float deadTime = 0;
	// final opening time, ms
	float total = 0;
};

/**
 * Gas injector model, isolated from the petrol injector model: own flow, square root differential
 * pressure compensation, pressure/temperature map, "calculated PW x RPM" correction map,
 * short pulse adder, dead time and minimum pulse width.
 */
class LpgInjectorModel {
public:
	// deltaPKpa and gasTempC may be NAN when not measured
	void prepare(float deltaPKpa, float gasTempC, float batteryVoltage);
	LpgPulse computePulse(float massGrams, float rpm) const;
	float getInjectionDuration(float massGrams, float rpm) const {
		return computePulse(massGrams, rpm).total;
	}

	float getFlowRatio() const {
		return m_flowRatio;
	}
	float getPressureTempCorrection() const {
		return m_pressureTempCorrection;
	}
	float getDeadTime() const {
		return m_deadTime;
	}
	float getMassFlowRate() const {
		return m_massFlowRate;
	}

private:
	float m_flowRatio = 1;
	float m_pressureTempCorrection = 1;
	float m_deadTime = 0;
	// g/s at the current differential pressure
	float m_massFlowRate = 0;
};

// Converts the gas pressure sensor reading to absolute kPa, NAN if the needed reference is missing.
float lpgGetAbsoluteGasPressure(float reading, uint8_t mode, float baroKpa, float mapKpa);

// Initial accumulator phase of a firing order slot: k/N values ordered for maximum spread.
float lpgBlendSlotPhase(size_t slot, size_t cylinders);

/**
 * [tag:lpg_alternating_blend] Per firing order slot sigma-delta modulator: each charge of a cylinder
 * is either all petrol or all LPG, the petrol count converges to the requested share and the
 * staggered start phases keep petrol charges spread over the firing order.
 */
class LpgSigmaDelta {
public:
	void reset(size_t slots);
	// true when this charge of the slot gets petrol
	bool step(size_t slot, float petrolShare);
	size_t getSlots() const {
		return m_slots;
	}
	float getAccumulator(size_t slot) const {
		return slot < MAX_CYLINDER_COUNT ? m_acc[slot] : 0;
	}

private:
	float m_acc[MAX_CYLINDER_COUNT] = {};
	size_t m_slots = 0;
};
