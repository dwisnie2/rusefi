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
`Off -> WaitConditions -> ValvePriming -> Switching -> Active`, plus latched `EmergencyFallback`,
`EmergencyStart` and `SwitchingToPetrol`. Runs in `onFastCallback`. Without smooth switching,
Switching is sequential per cylinder in firing order with `lpgCylinderSwitchDelayCycles` and
`lpgOverlapCycles` (overlap = the fresh cylinder gets the full petrol dose and the full LPG dose
while the gas lines fill; default 0 = break-before-make).
With `lpgSmoothSwitchEnabled` every cylinder blends and a ramp moves the petrol share by
`1/lpgSmoothSwitchCycles` per engine cycle (counted from crank revolutions): Switching ramps
100% -> target share, then Active. A button switch back to petrol enters `SwitchingToPetrol`,
ramps the current share up to 100% with the valves still open and only then goes Off.
Fallback, engine stop, sync loss and disabling LPG in the tune stay immediate (no ramp).
Fallback is latched until the button is pressed again or ignition is cycled.
[tag:lpg_valve_safety] Reducer and tank valves close in the same fast callback when the engine
stops turning or loses sync (only emergency-start priming may open them at standstill).

Switch conditions (`updateSwitchConditions`, every fast callback): outputs assigned, LPG sensors
OK, engine running, delay after start, reducer and coolant temperature (with hysteresis), min/max
RPM, max MAP, throttle limit. Each is published as `lpgCond*` (0 not met, 1 met, 2 not checked)
and shown in the General dialog; the first not met one is `lpgWaitReason`. A threshold of 0
disables its check (`lpgWarmStartCoolantTemp` 0 = no warm start, the normal delay applies).
Safety limits (fallback) are not affected.

[tag:lpg_debug_cylinder] `lpgDebugCylinderFuel[]` keeps selected cylinders on petrol while the
engine runs on LPG: `updateCylinderModes` forces their mode to Petrol, so they get the full petrol
dose and petrol timing, no LPG pulse. Cleared at power up and ignition off like the blend
override; `lpgDebugCylinderPetrol` flags it. Set in the Diagnostics dialog.

[tag:lpg_fuel_pump] With `lpgFuelPumpOffOnLpg` the petrol pump (`FuelPumpController`, all modes)
stops once no petrol has been injected for `lpgFuelPumpOffDelay` in Active / EmergencyStart
without a ramp (`isFuelPumpHeldOff`). Any petrol share, a debug petrol cylinder, a ramp or leaving
LPG runs it again at once. With `lpgFuelPumpRestartPressure` > 0 and a `FuelPressureLow` sensor
the pump runs while the rail pressure is below it (hysteresis `lpgFuelPumpPressureHysteresis`);
a failed configured sensor also runs it.

TS layout: General (conditions, sequence, fuel pump + compact status), Selector/Valves/Outputs
(button, LED, buzzer, valve and injector pins), Diagnostics (debug overrides, output tests).
State, wait and fault texts use `lpgStateList`/`lpgWaitReasonList`/`lpgFaultList`/
`lpgBlendModeList` in `tunerstudio.template.ini`, keep them in sync with the enums.

## Fuel split [tag:lpg_fuel_split]
`EngineState::periodicFastCallback` computes the petrol masses as usual, then
`LpgController::updateFueling` takes the LPG share:
`m_lpg = (cycle(+cranking mult) + AE * lpgAeMultiplier) * luaMult + luaAdd`
`* stoichPetrol/lpgStoichRatio * (lpgVe/petrolVe) * STFT * LPG LTFT * cylinder trim`, split by the
petrol share. DFCO, rev and limp cuts apply to both fuels because both use the same
`allowInjection` gate in `mainTriggerCallback`.

Petrol share (Active, Switching, SwitchingToPetrol):
`target = clamp(lpgPetrolShareTable(VE axes) + lpgPressurePetrolAdder(deltaP or Pgas) + dcRescue)`,
or `lpgBlendOverridePct` when the tuning override is on (cleared at power up and ignition off).
`dcRescue` ("Proportional petrol blend" duty cycle action) is found by bisection on the LPG
injector model: just enough petrol to keep the LPG pulse within `lpgMaxDutyCycle`.
During a smooth switch the applied share is `max(target, ramp)`.

Blend modes (`lpgBlendMode`):
- Simultaneous: every charge gets `share` petrol and `1 - share` LPG, each through its own
  injector model. A petrol pulse below `lpgMinPetrolBlendPw` is either dropped (`ClampToLpg`) or
  the share is delivered as whole cycles (`AutoAlternating`).
- [tag:lpg_alternating_blend] Alternating: each charge gets either the whole petrol or the whole
  LPG dose. `LpgSigmaDelta` keeps one accumulator per firing order slot, started at staggered
  phases `k/N` (`lpgBlendSlotPhase`) so petrol charges spread over the cylinders. Requires
  sequential petrol injection; duty cycle limited points always blend simultaneously because whole
  LPG pulses cannot get shorter. At 50% on an even cylinder count petrol and LPG alternate along
  the firing order within each engine cycle and every cylinder swaps fuel each cycle.
  The decision for a charge is taken when its spark is planned (`prepareCylinderIgnitionSchedule`,
  one cycle ahead) and consumed by the first of its two injection pulses (`m_lpgLeads` picks
  petrol or LPG event; the other one follows). Without a planned spark (spark cut) the leading
  pulse decides by itself so the fuel ratio holds.

LTFT: the petrol bank does not learn while any LPG is injected unless the share is 100%, the LPG
bank learns only on pure LPG in Active; both stop during a ramp.

Pulse width (`LpgInjectorModel`): `flowRatio = sqrt(deltaP / lpgReferenceDeltaP)`,
base PW from mass and flow, then `PW x RPM` correction table, `deltaP x Tgas` correction,
short pulse adder, dead time (battery x optional deltaP), clamp to `lpgMinPulseWidth`.
LPG pulses are always sequential on `enginePins.injectorsLpg[]` at their own start angle
(`InjectionEvent::lpgStartAngle`, petrol angle + `lpgInjectionTimingOffset`).

## Ignition and lambda
[tag:lpg_cylinder_ignition] Rusefi keeps one advance per cylinder (`EngineState::timingAdvance[]`)
and latches it into the `IgnitionEvent` right after the previous spark. With the LPG ignition table
`EngineState::periodicFastCallback` evaluates the full advance twice (LPG fraction forced to 0 and 1
via `setIgnitionFractionOverride`); the final advance is linear in the base table value, so each
cylinder gets `petrol + (lpg - petrol) * its LPG fraction`, knock retard, CLT/IAT, idle and limiter
corrections included. In alternating mode `getSparkAdvance` picks the petrol or LPG advance of the
fuel that cylinder's next charge gets. Target lambda (STFT target) is blended by the average LPG
fraction.

## Telemetry
`lpgActiveBlendMode`, `lpgTargetPetrolSharePct`, `lpgEffectivePetrolSharePct`,
`lpgRampPetrolSharePct`, `lpgPressureAdderPct`, `lpgDcRescueSharePct`, `lpgFuelFlowGs`,
`lpgPetrolBlendFlowGs`, `lpgTransitionActive`, `lpgBlendOverrideActive`.

## Persistence
- Driver request in backup RAM `LpgRequest` (BKP0R bits 24..31, marker 0xA0). BKP0R fields are
  updated under a critical section, see `backup_ram.cpp`.
- LPG LTFT: storage record `EFI_LPG_LTFT_RECORD_ID` (MFS / SD `lpg_ltft.bin`).

## Config enums [tag:lpg_config_enums]
`lpg_startup_mode_e`, `lpg_pressure_mode_e`, `lpg_map_source_e`, `lpg_dc_action_e`,
`lpg_blend_mode_e`, `lpg_min_pw_strategy_e`, `lpg_pressure_adder_source_e`, `lpg_cylinder_fuel_e` in
`rusefi_enums.h` must match the bit lists in `lpg_tables.txt`.

## Hardware config [tag:lpg_hardware_config]
Pins live in `engine_configuration_s` so pin changes are handled by `startPins/stopPins` in
`efi_gpio.cpp`; bench tests (`BENCH_LPG_*`) are allowed only with the engine stopped.

## Limitations
- Alternative tables and the petrol share map share the petrol VE / ignition / lambda axes.
- LPG injector flow is a single g/s value at `lpgReferenceDeltaP`.
- Alternating mode: the petrol wall film model is only updated on petrol charges. With an injection
  start before the previous spark of the same cylinder, fuel and timing of a charge can be one
  decision apart; wasted spark uses the timing of the firing cylinder.
- Boards with custom top-level menus do not show the LPG menu.
