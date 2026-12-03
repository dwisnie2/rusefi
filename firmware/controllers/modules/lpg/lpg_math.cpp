/**
 * @file lpg_math.cpp
 */

#include "pch.h"

#include "lpg_math.h"

// used when no gas temperature sensor is configured
static constexpr float LPG_DEFAULT_GAS_TEMP_C = 20;

LpgButtonEvent LpgButton::update(bool rawPressed, bool engineStopped, efitick_t nowNt, float debounceMs, float emergencyHoldSec) {
	if (rawPressed != m_candidate) {
		m_candidate = rawPressed;
		m_candidateTimer.reset(nowNt);
	}

	if (m_candidate != m_stable && m_candidateTimer.getElapsedSeconds(nowNt) * 1000 >= debounceMs) {
		m_stable = m_candidate;
		if (m_stable) {
			m_pressedTimer.reset(nowNt);
			m_longPressHandled = false;
		} else if (!m_longPressHandled) {
			return LpgButtonEvent::Toggle;
		}
	}

	if (m_stable && !m_longPressHandled && engineStopped && m_pressedTimer.getElapsedSeconds(nowNt) >= emergencyHoldSec) {
		m_longPressHandled = true;
		return LpgButtonEvent::EmergencyStart;
	}

	return LpgButtonEvent::None;
}

void LpgButton::reset() {
	m_stable = false;
	m_candidate = false;
	m_longPressHandled = false;
	m_candidateTimer.init();
	m_pressedTimer.init();
}

bool LpgFaultDebounce::update(bool condition, efitick_t nowNt, float debounceMs) {
	if (!condition) {
		m_pending = false;
		m_active = false;
		return false;
	}

	if (!m_pending) {
		m_pending = true;
		m_since.reset(nowNt);
	}

	if (m_since.getElapsedSeconds(nowNt) * 1000 >= debounceMs) {
		m_active = true;
	}

	return m_active;
}

void LpgFaultDebounce::reset() {
	m_pending = false;
	m_active = false;
}

void LpgInjectorModel::prepare(float deltaPKpa, float gasTempC, float batteryVoltage) {
	const float referenceDeltaP = config->lpgReferenceDeltaP;
	const bool deltaPValid = std::isfinite(deltaPKpa) && deltaPKpa > 0;

	m_flowRatio = (deltaPValid && referenceDeltaP > 0) ? sqrtf(deltaPKpa / referenceDeltaP) : 1;
	m_massFlowRate = config->lpgInjectorFlow * m_flowRatio;

	const float tableDeltaP = deltaPValid ? deltaPKpa : referenceDeltaP;
	const float tableGasTemp = std::isfinite(gasTempC) ? gasTempC : LPG_DEFAULT_GAS_TEMP_C;
	m_pressureTempCorrection = interpolate3d(
		config->lpgPressureTempCorrTable,
		config->lpgPtCorrTempBins, tableGasTemp,
		config->lpgPtCorrPressureBins, tableDeltaP
	);

	const float deadTimePressure = (config->lpgDeadTimeUseDeltaP && deltaPValid) ? deltaPKpa : referenceDeltaP;
	m_deadTime = interpolate3d(
		config->lpgDeadTimeTable,
		config->lpgDeadTimePressureBins, deadTimePressure,
		config->lpgDeadTimeBattBins, batteryVoltage
	);
}

LpgPulse LpgInjectorModel::computePulse(float massGrams, float rpm) const {
	LpgPulse pulse;
	if (!(massGrams > 0) || !(m_massFlowRate > 0)) {
		pulse.total = 0;
		return pulse;
	}

	pulse.basePw = massGrams / m_massFlowRate * 1000;
	pulse.pwCorrection = interpolate3d(
		config->lpgPwCorrectionTable,
		config->lpgPwCorrRpmBins, rpm,
		config->lpgPwCorrPwBins, pulse.basePw
	);
	pulse.pressureTempCorrection = m_pressureTempCorrection;

	float corrected = pulse.basePw * pulse.pwCorrection * pulse.pressureTempCorrection;
	pulse.shortPulseAdder = interpolate2d(corrected, config->lpgShortPulseBins, config->lpgShortPulseAdder);
	corrected = std::max(0.0f, corrected + pulse.shortPulseAdder);

	pulse.deadTime = m_deadTime;
	pulse.total = std::max(corrected + m_deadTime, (float)config->lpgMinPulseWidth);
	return pulse;
}

float lpgGetAbsoluteGasPressure(float reading, uint8_t mode, float baroKpa, float mapKpa) {
	switch (static_cast<lpg_pressure_mode_e>(mode)) {
	case lpg_pressure_mode_e::Gauge:
		return reading + baroKpa;
	case lpg_pressure_mode_e::DifferentialToMap:
		return reading + mapKpa;
	case lpg_pressure_mode_e::Absolute:
	default:
		return reading;
	}
}

float lpgBlendSlotPhase(size_t slot, size_t cylinders) {
	if (cylinders == 0 || slot >= cylinders) {
		return 0;
	}
	size_t k;
	if (cylinders % 2 == 0) {
		// neighbours in firing order sit half a period apart: 0, 1/2, 1/N, 1/2 + 1/N, ...
		k = slot / 2 + (slot % 2) * (cylinders / 2);
	} else {
		k = (slot * ((cylinders + 1) / 2)) % cylinders;
	}
	return (float)k / cylinders;
}

// shares such as 1/3 are not exact in float, the margin keeps whole windows exact
static constexpr float LPG_SIGMA_DELTA_EPSILON = 1e-4f;

void LpgSigmaDelta::reset(size_t slots) {
	m_slots = slots < MAX_CYLINDER_COUNT ? slots : MAX_CYLINDER_COUNT;
	for (size_t slot = 0; slot < MAX_CYLINDER_COUNT; slot++) {
		m_acc[slot] = lpgBlendSlotPhase(slot, m_slots);
	}
}

bool LpgSigmaDelta::step(size_t slot, float petrolShare) {
	const float share = clampF(0, petrolShare, 1);
	if (slot >= m_slots) {
		return share >= 1;
	}
	m_acc[slot] += share;
	if (m_acc[slot] >= 1 - LPG_SIGMA_DELTA_EPSILON) {
		m_acc[slot] -= 1;
		return true;
	}
	return false;
}
