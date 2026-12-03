#include "pch.h"

#include "lpg_math.h"

namespace {
struct ButtonClock {
	efitick_t now = 0;
	efitick_t after(int ms) {
		now += MS2NT(ms);
		return now;
	}
};
}

static constexpr float DEBOUNCE_MS = 50;
static constexpr float HOLD_SEC = 5;

TEST(LpgButton, BouncingPressTogglesExactlyOnceOnRelease) {
	LpgButton button;
	ButtonClock clock;

	// contact bounce shorter than the debounce time is ignored
	EXPECT_EQ(LpgButtonEvent::None, button.update(true, false, clock.after(0), DEBOUNCE_MS, HOLD_SEC));
	EXPECT_EQ(LpgButtonEvent::None, button.update(false, false, clock.after(10), DEBOUNCE_MS, HOLD_SEC));
	EXPECT_EQ(LpgButtonEvent::None, button.update(true, false, clock.after(10), DEBOUNCE_MS, HOLD_SEC));
	EXPECT_FALSE(button.isPressed());
	EXPECT_EQ(LpgButtonEvent::None, button.update(true, false, clock.after(60), DEBOUNCE_MS, HOLD_SEC));
	EXPECT_TRUE(button.isPressed());

	// holding the button with the engine running never repeats the toggle
	for (int i = 0; i < 200; i++) {
		EXPECT_EQ(LpgButtonEvent::None, button.update(true, false, clock.after(50), DEBOUNCE_MS, HOLD_SEC));
	}

	// a release bounce does not toggle either, the debounced release toggles once
	EXPECT_EQ(LpgButtonEvent::None, button.update(false, false, clock.after(10), DEBOUNCE_MS, HOLD_SEC));
	EXPECT_EQ(LpgButtonEvent::None, button.update(true, false, clock.after(10), DEBOUNCE_MS, HOLD_SEC));
	EXPECT_EQ(LpgButtonEvent::None, button.update(false, false, clock.after(10), DEBOUNCE_MS, HOLD_SEC));
	EXPECT_EQ(LpgButtonEvent::Toggle, button.update(false, false, clock.after(60), DEBOUNCE_MS, HOLD_SEC));
	for (int i = 0; i < 20; i++) {
		EXPECT_EQ(LpgButtonEvent::None, button.update(false, false, clock.after(50), DEBOUNCE_MS, HOLD_SEC));
	}
}

TEST(LpgButton, LongHoldWithStoppedEngineArmsEmergencyStartOnce) {
	LpgButton button;
	ButtonClock clock;

	button.update(true, true, clock.after(0), DEBOUNCE_MS, HOLD_SEC);
	button.update(true, true, clock.after(60), DEBOUNCE_MS, HOLD_SEC);
	ASSERT_TRUE(button.isPressed());

	int emergencyEvents = 0;
	// 4.9 s after the debounced press: not yet
	for (int i = 0; i < 49; i++) {
		EXPECT_EQ(LpgButtonEvent::None, button.update(true, true, clock.after(100), DEBOUNCE_MS, HOLD_SEC));
	}
	for (int i = 0; i < 30; i++) {
		if (button.update(true, true, clock.after(100), DEBOUNCE_MS, HOLD_SEC) == LpgButtonEvent::EmergencyStart) {
			emergencyEvents++;
		}
	}
	EXPECT_EQ(1, emergencyEvents);

	// releasing after a long press is not a toggle
	EXPECT_EQ(LpgButtonEvent::None, button.update(false, true, clock.after(10), DEBOUNCE_MS, HOLD_SEC));
	EXPECT_EQ(LpgButtonEvent::None, button.update(false, true, clock.after(60), DEBOUNCE_MS, HOLD_SEC));
}

TEST(LpgButton, ShortPressWithStoppedEngineStillToggles) {
	LpgButton button;
	ButtonClock clock;

	button.update(true, true, clock.after(0), DEBOUNCE_MS, HOLD_SEC);
	button.update(true, true, clock.after(60), DEBOUNCE_MS, HOLD_SEC);
	EXPECT_EQ(LpgButtonEvent::None, button.update(true, true, clock.after(1000), DEBOUNCE_MS, HOLD_SEC));
	button.update(false, true, clock.after(0), DEBOUNCE_MS, HOLD_SEC);
	EXPECT_EQ(LpgButtonEvent::Toggle, button.update(false, true, clock.after(60), DEBOUNCE_MS, HOLD_SEC));
}

TEST(LpgFaultDebounce, ReportsOnlyPersistentConditions) {
	LpgFaultDebounce fault;
	efitick_t now = 0;

	EXPECT_FALSE(fault.update(true, now, 500));
	now += MS2NT(400);
	EXPECT_FALSE(fault.update(true, now, 500));
	// a short recovery restarts the debounce
	now += MS2NT(10);
	EXPECT_FALSE(fault.update(false, now, 500));
	now += MS2NT(10);
	EXPECT_FALSE(fault.update(true, now, 500));
	now += MS2NT(450);
	EXPECT_FALSE(fault.update(true, now, 500));
	now += MS2NT(60);
	EXPECT_TRUE(fault.update(true, now, 500));
	EXPECT_TRUE(fault.isActive());
	EXPECT_FALSE(fault.update(false, now, 500));
}

static void neutralLpgInjector() {
	config->lpgInjectorFlow = 2.0f;
	config->lpgReferenceDeltaP = 100;
	config->lpgMinPulseWidth = 0;
	setTable(config->lpgDeadTimeTable, 1.0f);
	setTable(config->lpgPwCorrectionTable, 1.0f);
	setTable(config->lpgPressureTempCorrTable, 1.0f);
	setArrayValues(config->lpgShortPulseAdder, 0);
}

TEST(LpgInjectorModel, FlowDeltaPCompensationAndDeadTime) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	neutralLpgInjector();

	LpgInjectorModel model;
	model.prepare(100, 20, 14);
	auto pulse = model.computePulse(0.010f, 2000);
	// 10 mg at 2 g/s
	EXPECT_NEAR(5.0f, pulse.basePw, 1e-4);
	EXPECT_NEAR(1.0f, pulse.deadTime, 1e-4);
	EXPECT_NEAR(6.0f, pulse.total, 1e-4);

	// four times the reference delta P doubles the flow: sqrt(dP / dPref)
	model.prepare(400, 20, 14);
	EXPECT_NEAR(2.0f, model.getFlowRatio(), 1e-5);
	EXPECT_NEAR(2.5f, model.computePulse(0.010f, 2000).basePw, 1e-4);

	// unknown delta P falls back to the reference flow
	model.prepare(NAN, NAN, 14);
	EXPECT_NEAR(1.0f, model.getFlowRatio(), 1e-6);

	// dead time follows battery voltage (bins 8..15 V, 12 V is index 4)
	for (size_t row = 0; row < efi::size(config->lpgDeadTimeTable); row++) {
		config->lpgDeadTimeTable[row][4] = 2.0f;
	}
	model.prepare(100, 20, 12);
	EXPECT_NEAR(2.0f, model.getDeadTime(), 1e-4);
	EXPECT_NEAR(7.0f, model.computePulse(0.010f, 2000).total, 1e-4);

	// no fuel, no pulse; minimum opening time otherwise
	EXPECT_FLOAT_EQ(0, model.computePulse(0, 2000).total);
	config->lpgMinPulseWidth = 9;
	EXPECT_NEAR(9.0f, model.computePulse(0.001f, 2000).total, 1e-4);
}

TEST(LpgInjectorModel, CalculatedPwByRpmCorrectionMap) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	neutralLpgInjector();

	// X axis: calculated PW without dead time (5 ms is column 5), Y axis: RPM (2000 is row 2)
	config->lpgPwCorrectionTable[2][5] = 1.1f;

	LpgInjectorModel model;
	model.prepare(100, 20, 14);
	auto pulse = model.computePulse(0.010f, 2000);
	EXPECT_NEAR(5.0f, pulse.basePw, 1e-4);
	EXPECT_NEAR(1.1f, pulse.pwCorrection, 1e-3);
	EXPECT_NEAR(5.0f * 1.1f + 1.0f, pulse.total, 1e-3);

	// another RPM row stays neutral
	EXPECT_NEAR(1.0f, model.computePulse(0.010f, 3000).pwCorrection, 1e-3);
	// another calculated PW column stays neutral (2.5 ms is column 2)
	EXPECT_NEAR(1.0f, model.computePulse(0.005f, 2000).pwCorrection, 1e-3);

	// short pulse adder applies to the corrected pulse
	setArrayValues(config->lpgShortPulseAdder, 0.3f);
	EXPECT_NEAR(5.0f * 1.1f + 0.3f + 1.0f, model.computePulse(0.010f, 2000).total, 1e-3);
}

TEST(LpgInjectorModel, DeltaPByGasTemperatureCompensationMap) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	neutralLpgInjector();

	// X axis: delta P (100 kPa is column 2), Y axis: gas temperature (20 C is row 3)
	config->lpgPressureTempCorrTable[3][2] = 0.9f;

	LpgInjectorModel model;
	model.prepare(100, 20, 14);
	EXPECT_NEAR(0.9f, model.getPressureTempCorrection(), 1e-3);
	EXPECT_NEAR(5.0f * 0.9f + 1.0f, model.computePulse(0.010f, 2000).total, 1e-3);

	// other temperature row stays neutral, physical compensation still applies
	model.prepare(400, 80, 14);
	EXPECT_NEAR(1.0f, model.getPressureTempCorrection(), 1e-3);
	EXPECT_NEAR(2.5f + 1.0f, model.computePulse(0.010f, 2000).total, 1e-3);
}

TEST(LpgPressure, AbsoluteGasPressureByMeasurementMode) {
	EXPECT_FLOAT_EQ(250, lpgGetAbsoluteGasPressure(250, (uint8_t)lpg_pressure_mode_e::Absolute, 100, 40));
	EXPECT_FLOAT_EQ(350, lpgGetAbsoluteGasPressure(250, (uint8_t)lpg_pressure_mode_e::Gauge, 100, 40));
	EXPECT_FLOAT_EQ(290, lpgGetAbsoluteGasPressure(250, (uint8_t)lpg_pressure_mode_e::DifferentialToMap, 100, 40));
}
