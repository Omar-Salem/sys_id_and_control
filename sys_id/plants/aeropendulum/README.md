# Aeropendulum nonlinear identification

Run `setup_sys_id_paths` from the repository root, then
`run_aeropendulum_open_loop`. Requires MATLAB System Identification Toolbox.
This script collects hardware data; it prompts before each independent pulse.

Prerequisites:

- A thrust-stand static map (`thrust_stand/data/thrust_stand_static_map_*.mat`).
- A successful output-sanity and step-response validation using
  `validate_aeropendulum`.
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
are estimated from pendulum data. The motor-off step tail seeds gravity and damping.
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
reselection or refitting. `modelFit` saves all successful models, ranking,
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

Run `validate_aeropendulum` after `setup_sys_id_paths`. The main script
builds the plant configuration, runs both validation stages, and exposes `protocol`, `outputSanity`, and `systemDynamics` in the workspace.
`aeropendulumValidation` contains both results and the raw captures.

Only two stages run: angle-target output sanity, followed by a FOPDT step-response
fit. Sanity increases the ESC command by 1% of full scale (10 us) until final-window
median excursion reaches pi/4 rad (45 degrees) from the captured hanging baseline.
Comparisons use radians. Each trial uses a 1-second motor-off interval and a
5-second hold; the last 30% of the hold determines excursion. The configured
command ceiling is the smaller of the operating limit and the physics/thrust-map
selection (including uncertainty, reserve and back-off). This is calculated
before any acquisition. Validation does not load or estimate deadzone. Before each powered
trial, a motor-off capture checks hanging rest; an unreachable target fails the
stage without exceeding the ceiling. Raw pitch is the primary
analysis output; filtered pitch remains in the captures for diagnostics.
The step command is selected from the newest thrust-stand static map using:

`(1 + thrustError) * max(abs(thrust(u) - thrust(off))) * motorArm * thetaLimit`
`<= 0.8 * mass * g * (0.9 * estimatedCOMArm) * (1 - cos(thetaLimit))`.

The maximum is evaluated over commands from motor-off to the candidate, including
map extrema. The selected command receives another 15% back-off above motor-off.
The lower COM bound covers ±10% arm uncertainty. Ignoring damping and using work
at the excursion limit accounts for acceleration and overshoot from hanging rest;
a static torque balance would not. Nonzero starting kinetic energy is not covered:
allow the pendulum to settle at hanging rest before the dynamics experiment.
`safeStep.thrustMapRelativeUncertainty` defaults to a 20% upper thrust allowance.
This is a configurable assumption, not a measured error bound; it must cover map
error and transient thrust overshoot. Use the same supply, motor and propeller as
the calibration. Validation uses a 1-second baseline and 5-second powered hold for the step check.
It does not acquire ringdown data or estimate passive model parameters.
Noise/sample-rate checks are not run.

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

The calculated step ceiling is reduced by a further 15% of its increment above
motor-off, rounded downward, before use. Its work is rechecked after back-off.
The suggested whole-percent operating cap also receives this back-off and is
rounded downward. This margin is additional to the 20% energy reserve; neither
margin quantifies uncertainty in the thrust map itself.


## Open-loop deadzone discovery

After dynamics identification, open-loop stage 2 runs bounded breakaway command discovery.
Two consecutive plateaus above the movement/noise threshold confirm the breakaway command. It checkpoints configuration, raw captures and command bounds to the
fixed `data/aeropendulum_deadzone.mat` file. Only this filename is loaded.
Compatible confirmed checkpoints start the search at the last nonmoving command;
the current physics/thrust-map ceiling is always enforced. `deadzone` holds the
result, including `ArtifactPath` and `ReusedArtifactPath`. This measures pendulum
motion onset, not unloaded motor spin-up or release hysteresis.

## Passive dynamics identification

`run_aeropendulum_open_loop` begins with an energy-bounded powered step and
continuous motor-off decay capture. It estimates natural frequency, damping
ratio, gravity gain and damping to initialize the nonlinear model. No prior
ringdown file or manual raising is required. The fixed
`data/aeropendulum_ringdown.mat` stores the powered capture, motor-off data and
estimates. The initial `ringdown.motorOffSettlingSeconds` allows thrust to decay.
Checks run every `ringdown.checkIntervalSeconds` (2 seconds); two consecutive
checks with new peaks and at most 5% parameter change stop acquisition. The
60-second maximum is a timeout. At least four same-side peaks within 15 degrees
are required for the small-angle estimate. Review whether the coast-down interval
and linear approximation suit the rig. These results are identification seeds.
The manual drop-test script has been removed; the reusable ringdown analyzer remains.

The open-loop script follows the DC motor stage order: system dynamics, breakaway
command, datasets, richness checks, then model fitting and ranking. Nonlinear
model initialization and independent test diagnostics are part of the fitting stage. Plant classes own acquisition and
model initialization; shared model-fitting code ranks candidates. Timing and
failure reporting cover the whole workflow. Results and per-capture checkpoints
use the fixed `data/aeropendulum_open_loop.mat` artifact.

## Dataset richness gate

After dataset acquisition and before model initialization/fitting, the open-loop
script saves `richness.CheckTable` and stops if any split fails. Each split must
contain at least three distinct pulse amplitudes, usable finite records, an input
Hankel information condition number no greater than 1e7 (using twice the largest
candidate order), at least 5% non-DC input spectral power at or above the measured
natural frequency, and response/noise ratio of at least nine in every experiment.
Thresholds are configured under `nonlinearIdentification.richness`. The gate
checks the acquired data; it does not guarantee nonlinear parameter identifiability
or discover a nonlinear order. Sparse slow pulses may fail and need redesigned
excitation within the existing physical envelope. Training, validation and test
checks do not fit or rank models; model ranking still uses validation only.

The common workspace results follow the DC motor script: `systemDynamics`,
`deadzone`, `identification`, `richness`, `richness_check_table`, `modelFit`,
`candidateRows`, `bestCandidate`, and `best_model`. The fixed artifact saves
`modelFit` and `best_model`. Aeropendulum discovery estimates breakaway only;
it does not estimate the DC motor hold command. Its independent evaluation
captures remain named `test` because they are not extrapolation experiments.

## Plant uncertainty

Open-loop stage 6 uses `model_fitting.NonlinearModelUncertaintyEstimator` and
saves `modelUncertainty` plus `worst_case_relative_model_error`. The highest-ranked
candidate from each fitted family is simulated with zero initial conditions on
the same validation captures. It reports family disagreement and measured
simulation residual separately, divided by the nominal output spectrum.
The combined envelope is the larger observed discrepancy at each retained bin.
Each independent record is mean-centered and Hann-windowed separately; recordings
are never concatenated across resets. Frequency spacing is limited by the shortest
training record. The grid retains bins with training input power above a
configurable fraction of its peak. Each validation experiment additionally needs
sufficient input power and nominal output power; unsupported entries stay NaN.
Thresholds and grid size are in `nonlinearIdentification.uncertainty`.

Results include per-experiment support masks, input and angle ranges, residual
RMS, frequency envelopes and the worst observed relative error. These are empirical
spectral discrepancies over measured trajectories, not local linearizations,
statistical confidence intervals, or a certified robust uncertainty bound.
The held-out test set is not used to estimate this diagnostic. Weak pulse-spectrum
bins and near-zero nominal response are excluded and remain visibly unsupported.
At least two successful model families are required; failures stop uncertainty
estimation without overwriting the previously saved fitted model.

## Plant layout

Like the DC motor plant, `open_loop/scripts/` contains runnable entry points and
`open_loop/classes/` contains policies, acquisition, discovery and analysis.
There are no aeropendulum workflow functions in a separate `functions/` folder.
The scripts construct stage objects and call `run`. `AeropendulumStepSafety`
owns the common energy bound, thrust-map selection and operating-limit audit;
`AeropendulumDeadzoneDiscovery` owns its cache signature and breakaway search.
Ringdown acquisition and analysis, output sanity, response assessment, movement
discovery and model candidates each have a named class. The nonlinear EOM stays
at the plant root because MATLAB's grey-box estimator calls it by filename.
