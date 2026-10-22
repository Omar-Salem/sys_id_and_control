# Aeropendulum nonlinear identification

Run `setup_sys_id_paths` from the repository root, then
`run_aeropendulum_open_loop`. Requires MATLAB System Identification Toolbox.
This script collects hardware data; it prompts before each independent pulse.

Prerequisites:

- A thrust-stand static map (`thrust_stand/data/thrust_stand_static_map_*.mat`).
- A motor-off drop test (`aeropendulum/data/aeropendulum_drop_test_*.mat`).
- A successful output-sanity and step-response validation using
  `run_aeropendulum_validation`.
- Calibration and rig configuration matching the current supply, propeller,
  mass, and geometry. The newest artifact by file date is used; check these
  files before running. Artifact compatibility is not automatically certified.

The `nonlinearIdentification` section of `config.json` controls pulse levels,
training/validation/test hold durations, motor-off intervals and rest tolerance.
Three progressively increasing command levels are used by default, with a
separate validation and test captures at each level. Every pulse must start at hanging
rest. The maximum command is capped by the existing work-energy step selection
and configured actuator limits. This is a conservative initial data envelope,
not whole-range certification. Do not extend it by applying arbitrary repeated
excitation: the existing bound assumes a start at rest and no thrust overshoot.
Angle and pre-pulse rest checks occur AFTER each complete acquisition, not live.

Each raw run is saved before analysis. Raw and filtered angles remain in the
artifact; identification uses only raw pitch, unwrapped and centered on that
capture's pre-pulse median. Thus a hanging reading near 1.6 rad is supported.
Angle increases in the sensor's positive direction; no horizontal-zero or
thrust-direction assumption is required.

The continuous nonlinear grey-box model (`aeropendulum_nonlinear_eom.m`)
uses states angle from hanging, angular rate and actuator-induced angular
acceleration. It does not consume the thrust map:

```
v = max(0, (command - motorOff)/commandSpan - deadband)
targetAcceleration = linearCommandGain*v + quadraticCommandGain*v^2
angleAcceleration = -gravityGain*sin(angle) - damping*angularRate + actuatorState
actuatorStateRate = (targetAcceleration - actuatorState)/tau
```

Gravity, damping, both command coefficients, deadband and actuator time constant
are estimated from pendulum data. The drop test only seeds gravity and damping.
The static thrust map is used for experiment bounds and the operating-limit
audit only, never as the fitted actuator characteristic or a parameter seed.
The actuator state is not a thrust measurement in newtons: identifying a
separate thrust scale and torque gain from angle alone would be ambiguous.
The model assumes viscous damping and first-order actuator dynamics; angle-
dependent aerodynamic effects, dry friction and separate motor-speed states
are not represented. Validate the fitted command characteristic and residuals
before extending the measured envelope. Three pulse levels provide limited
support for distinguishing deadband and curvature; add more distinct levels
within a justified envelope if these parameters are poorly determined.

Model comparison fits the physics EOM, sigmoid-network nonlinear ARX and
Hammerstein-Wiener candidates. `modelOrders`, `nonlinearUnits` and
`maximumFitIterations` configure the search. These neural candidates are NLARX
networks, not neural state-space models. The existing `NonLinearModelFitter`
interface is unchanged; `model_fitting.NonlinearModelComparison` handles this
three-way split explicitly.

Training alone estimates parameters. Validation ranks candidates by worst
experiment free-running simulation fit, then mean fit and parameter count.
Every experiment must yield finite fit; failed candidates and error messages
are retained. The random seed is fixed and the caller's RNG state restored.
The winner is then evaluated once on independent test captures, without
reselection or refitting. `modelComparison` saves all successful models, ranking,
failures and per-experiment test fits. Test failure is recorded as unavailable,
not silently discarded. Ranking does not imply automatic model acceptance.

All families receive angle relative to hanging and ESC command above motor-off
in microseconds. This gives the same zero equilibrium/initial conditions across
families. Only the EOM normalizes by the tested command span internally.
Independent test simulation uses zero initial states and different pulse durations.
The MAT artifact records datasets, calibration paths, selected model, simulation fits,
and actual training/validation angle ranges. Compare and residual plots support
manual review; no automatic model acceptance is claimed. Residuals and coverage
must be reviewed before treating the model as valid across a larger range.
No linear candidates, controller tuning or firmware generation are performed.

## Validation

Run `run_aeropendulum_validation` after `setup_sys_id_paths`. Like the DC motor
entry script, it builds the plant configuration, calls a plant workflow, and
exposes `protocol`, `outputSanity`, and `systemDynamics` in the workspace.
`aeropendulumValidation` contains both results and the raw captures.

Only two stages run: angle-target output sanity, followed by a FOPDT step-response
fit. Sanity increases the ESC command by 1% of full scale (10 us) until final-window
median excursions reach 5, 10, and 15 degrees from the captured hanging baseline.
Comparisons use radians. Each trial uses a 1-second motor-off interval and a
5-second hold; the last 30% of the hold determines excursion. The configured
operating limit remains the command ceiling; an unreachable target fails the stage. Raw pitch is the primary
analysis output; filtered pitch remains in the captures for diagnostics.
The absolute ESC step command is fixed at `stepCommandUs = 1150` microseconds in
`open_loop/scripts/run_aeropendulum_validation.m`. The step uses the shared
planner's 1-second baseline and 5-second hold. Validation does not load a thrust
map, discover a dynamics command, or run noise/sample-rate checks.

The sanity staircase also estimates rising-command deadzone from two consecutive
plateaus exceeding the larger of the configured minimum movement and baseline
noise multiplier. `outputSanity.Deadzone` records confirmation, command bounds,
breakaway command and width above motor-off. This measures pendulum motion onset,
not unloaded motor rotation or release hysteresis. Each capture checkpoints the
estimate, configuration and raw runs to `data/aeropendulum_deadzone_*.mat`,
including when targets are not reached. An unconfirmed estimate has a NaN
breakaway command. The artifact path is `outputSanity.DeadzoneArtifactPath`.

## Manual movement sanity check

Run `run_aeropendulum_movement_sanity` after `setup_sys_id_paths` to open an ESC
slider with live command echo, absolute pitch, excursion and an angle plot.
This sends real motor commands using the configured operating range, without
the thrust-map step cap. It starts at motor-off, records one second of hanging
baseline, then enables the slider. Increase gradually to observe thrust onset.
MOTOR OFF returns the slider to minimum; STOP AND SAVE or closing the window
ends the session with a motor-off tail. The maximum session is 60 seconds.
Reaching the configured excursion limit also ends the session. These checks
run on the host, with about 0.5 seconds of queued commands plus network
latency (longer during startup); they are not a
hardware emergency stop. The returned capture is saved in the plant data folder.

The calculated step ceiling is reduced by a further 10% of its increment above
motor-off, rounded downward, before use. Its work is rechecked after back-off.
The suggested whole-percent operating cap also receives this back-off and is
rounded downward. This margin is additional to the 20% energy reserve; neither
margin quantifies uncertainty in the thrust map itself.


Later validation runs reuse the newest confirmed deadzone checkpoint whose saved
configuration exactly matches the current configuration. The staircase starts
at its last nonmoving command (at least one increment above motor-off) and
remeasures onset and all angle targets. Unconfirmed or incompatible files are
skipped. A fresh hanging baseline is always captured. The console and
`outputSanity.ReusedDeadzoneArtifactPath` identify the reused file. Stage 2
continues to use the script's fixed 1150 us command.
