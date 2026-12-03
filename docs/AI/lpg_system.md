# LPG (sequential gas injection) system

Module: `firmware/controllers/modules/lpg/` (`MODULE_LPG`, `LpgController` engine module).
Enabled by default (`MODULE_LPG ?= yes` in `modules.mk`); a board opts out with `MODULE_LPG = no`
in `board.mk` and `#define ts_show_lpg false` in `prepend.txt` (done for `small-can-board`).
Tests: `unit_tests/tests/lpg/`. TunerStudio: top-level menu "LPG" between Fuel and Ignition.

## Files
- `lpg_engineConfiguration.txt` - enable bit, LPG injector/valve/LED/buzzer/switch pins, sensor
  hardware (`lpgPressureSensor`, `lpgMapSensor`, gas/reducer thermistors, tank level channel).
- `lpg_tables.txt` - calibration in the `persistent_config_s` tail (`config->lpg*`): switching
  conditions, safety limits, injector model, correction maps, alternative VE/ignition/lambda tables.
- `lpg_state.txt` - live data `lpg_state_s` (prefix "LPG", gauge category "LPG").
- `lpg_controller.*` - state machine, outputs, fuel split, ignition/lambda blending.
- `lpg_math.*` - button (toggle / emergency start), fault debounce, injector model.
- `lpg_sensors.*` - sensor registration (`SensorType::Lpg*`). `lpg_ltft.*` - separate LPG LTFT bank.

## State machine
`Off -> WaitConditions -> ValvePriming -> Switching -> Active`, plus latched `EmergencyFallback`
and `EmergencyStart`. Runs in `onFastCallback`. Switching is sequential per cylinder in firing
order with `lpgCylinderSwitchDelayCycles` and `lpgOverlapCycles` (overlap = the fresh cylinder gets
the full petrol dose and the full LPG dose while the gas lines fill; default 0 = break-before-make).
Fallback is latched until the button is pressed again or ignition is cycled.
[tag:lpg_valve_safety] Reducer and tank valves close in the same fast callback when the engine
stops turning or loses sync (only emergency-start priming may open them at standstill).

## Fuel split [tag:lpg_fuel_split]
`EngineState::periodicFastCallback` computes the petrol masses as usual, then
`LpgController::updateFueling` takes the LPG share:
`m_lpg = (cycle(+cranking mult) + AE * lpgAeMultiplier) * luaMult + luaAdd`
`* stoichPetrol/lpgStoichRatio * (lpgVe/petrolVe) * STFT * LPG LTFT * cylinder trim * lpg fraction`.
Petrol masses are scaled by the returned petrol factor (0 when fully on LPG, unless petrol share
table / `lpgMinPetrolBlendPw` / duty-cycle limit keep some petrol). DFCO, rev and limp cuts apply
to both fuels because both use the same `allowInjection` gate in `mainTriggerCallback`.

Pulse width (`LpgInjectorModel`): `flowRatio = sqrt(deltaP / lpgReferenceDeltaP)`,
base PW from mass and flow, then `PW x RPM` correction table, `deltaP x Tgas` correction,
short pulse adder, dead time (battery x optional deltaP), clamp to `lpgMinPulseWidth`.
LPG pulses are always sequential on `enginePins.injectorsLpg[]` at their own start angle
(`InjectionEvent::lpgStartAngle`, petrol angle + `lpgInjectionTimingOffset`).

## Ignition and lambda
`getBaseIgnitionAdvance` / `getTargetLambda` blend the petrol and LPG tables by the LPG fuel
fraction. All timing corrections (CLT, IAT, idle, knock retard) are applied on top.

## Persistence
- Driver request in backup RAM `LpgRequest` (BKP0R bits 24..31, marker 0xA0).
- LPG LTFT: storage record `EFI_LPG_LTFT_RECORD_ID` (MFS / SD `lpg_ltft.bin`).

## Config enums [tag:lpg_config_enums]
`lpg_startup_mode_e`, `lpg_pressure_mode_e`, `lpg_map_source_e`, `lpg_dc_action_e` in
`rusefi_enums.h` must match the bit lists in `lpg_tables.txt`.

## Hardware config [tag:lpg_hardware_config]
Pins live in `engine_configuration_s` so pin changes are handled by `startPins/stopPins` in
`efi_gpio.cpp`; bench tests (`BENCH_LPG_*`) are allowed only with the engine stopped.

## Limitations
- Alternative tables share the petrol VE / ignition / lambda axes.
- LPG injector flow is a single g/s value at `lpgReferenceDeltaP`.
- Boards with custom top-level menus do not show the LPG menu.
