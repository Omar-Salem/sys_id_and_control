# Aeropendulum system identification

From the repository root in MATLAB, run `setup_sys_id_paths`, then
`validate_aeropendulum` or `run_aeropendulum_open_loop`.
Control System Toolbox, System Identification Toolbox and Signal Processing
Toolbox are required.
Use the aeropendulum open-loop firmware with its matching plant configuration.
Firmware reports `filteredPitchAngle` as the primary measurement and
`rawPitchAngle` as a diagnostic, both in radians, matching the DC motor output
order. Without a filter, the primary signal passes through unchanged. MATLAB
analyses always use the primary measurement. Rebuild and flash matching firmware
before acquisition when changing the output channel count or order.
The repository-wide measurement contract is in `AGENTS.md`: filtered outputs
drive control, protection, identification and response validation for every plant.
Channels marked `diagnostic` are excluded from response checks and identification
datasets. Raw diagnostics remain available for noise analysis and filter replay.
Firmware logs and protects using the same filtered sample from a single sensor
read per tick; no-filter operation passes that measurement through unchanged.

Free-rig experiments verify hanging rest before applying power. One session-wide
`acquisition.BaselineGuard` acquires ordinary two-second motor-off blocks and uses
`filteredPitchAngle`. The first stable block fixes the hanging baseline; later
blocks must have both a median within the rest tolerance of that baseline and
a 5th-to-95th percentile span below the same tolerance. Failed checks repeat
with the motor off. `validation.movementDiscovery.maximumRestSpanDegrees`
sets the tolerance (0.5 degrees, converted to radians), and
`maximumRestWaitSeconds` bounds motor-off observation time (60 seconds by
default). A timeout stops the next powered capture. Validation and open-loop
reuse one baseline throughout their respective sessions; results retain it.

## Validation

`validate_aeropendulum` collects steady and dynamic noise evidence before conditional filter design:

1. Output sanity: a fixed ascending staircase up to the selected 1130 us
   step command. The measured baseline is around 1.6 rad and pitch decreases
   as the arm rises; excursions are relative to that baseline.
2. Step dynamics: the shared planner, acquisition and analysis on a bounded
   powered step (1-second baseline, 5-second hold). MATLAB `procest` fits a
   second-order underdamped model with delay (`P2DU`) to capture overshoot and
   ringing. Its reported `Tau` is the oscillation's decay-envelope time constant.
   The DC motor keeps its first-order fitter.
3. Sample-rate audit: reuse the shared audit against the fitted model before
   noise profiling. Acquisition already checks timestamps and sample-period
   tolerance. This audit checks plant-dynamics resolution; it does not establish
   that motor vibration is free of aliasing. Verify the BMI160 output rate and
   filter settings before vibration measurements.
4. Noise profile: reuse the motor-off baseline and settled powered-step samples
   from stage 2 when its powered tail contains the required analysis window.
   Otherwise acquire one uninterrupted adaptive hold at the same bounded command,
   with fitted settling time plus a bandwidth-derived analysis window for both
   the motor-off baseline and powered hold. Initial motor-off settling, powered
   transients and the final motor-off tail are excluded from noise analysis.
   Stationarity is checked after three fixed bandwidth-derived windows, then
   once per additional window until a final stable sequence is established or
   `steadyWindow.maximumObservationWindows` is reached (six by default). The
   powered step is never restarted to extend observation. All complete windows
   are retained; failed checks report measured mean/drift/RMS values and limits.
   Extension depends only on stationarity, never on finding lower noise.
   Completed acquisitions stop the motor. Steady analysis uses motor-off and bounded
   free-step evidence. Native-bin spectra, in-band RMS, total RMS and window
   stability are reported, preserving the early transient windows as diagnostics.
   The shared cleanliness gate checks finite output, response span, spectral
   resolution and the configured noise limits on the established steady sequence.
   Both plants use the shared dynamics-band spectrum and residual spectrogram.
   Noise profiling then acquires its own moving-operation trials through
   `NoiseProfileAnalysis.acquire_dynamic`: five bounded two-tone captures by default,
   each covering two cycles of the lower bandwidth-scaled tone. Motor-off resets
   use fitted settling time, and the rest guard runs before every trial. Trial
   count, cycle coverage and the dynamic noise limit belong to
   `validation.noiseProfile.dynamic`. Time-local robust residuals across these
   unaligned trials measure response variation without treating the commanded
   plant response itself as noise. These are independent of repeatability data.
5. Filter design: when either steady or dynamic noise profiling fails, replay
   raw diagnostic channels from the noise-profile step and dynamic trials. Each
   full acquisition is filtered independently, including reset periods, using
   firmware initialization and single-precision coefficients. Candidates must
   pass steady and dynamic noise limits and gain/phase constraints. Dynamic
   residual spectra also contribute notch candidates. Candidate reports include
   dynamic noise headroom. Reduced RMS does not demonstrate correction of bias,
   aliasing or performance outside the captured operating conditions.
6. Repeatability: after noise profiling and filter validation pass, the unchanged
   shared `RepeatabilityAnalysis` acquires five fresh 5-second bounded two-tone
   runs. It enforces its own 5% threshold immediately. Its captures are never
   inputs to filter design. Diagnostics report starting conditions, command
   mismatches, cadence, peak deviations and descriptive lag/gain/offset fits;
   these fits never alter acceptance. Results are saved before the gate to
   `data/aeropendulum_repeatability.mat`.

Noise-profile evidence is saved separately to `data/aeropendulum_noise_profile.mat`.

`measurement_filtering.MeasurementFilterDesigner`, `measurement_filtering.MeasurementFilterCandidates` and
`measurement_filtering.MeasurementFilterDesignReport` live in the root `+measurement_filtering` package. The designer
accepts filter settings, explicit sample-rate/band/noise requirements and a
`measurement_filtering.MeasurementFilterDesignPolicy`. `measurement_filtering.RecordedStepFilterDesignPolicy` replays the
pendulum's diagnostic channel and fixes the steady replay interval.
`measurement_filtering.OperationalFilterDesignPolicy` combines it with repeated
dynamic records and reports dynamic headroom per candidate. The shared
engine has no dependency on angle channels, plant configuration or acquisition.
Other plants can implement the same evidence/assessment contract without copying
the search, ranking, replay implementation or reporting.

The search includes Butterworth IIR low-pass filters, Hamming-window FIR low-pass
filters, second-order Butterworth band-stop notches, and one notch cascaded with
each Butterworth low-pass candidate. `lowPassFirOrders` controls the FIR order
search (including odd orders). FIR candidates are converted to SOS for the same
single-precision replay and firmware generation used by IIR candidates. Their
requested `CutoffHz` is reported alongside the achieved quantized-response
`AchievedCutoffHz` (-3 dB, sampled on the response grid; NaN if no crossing
occurs below Nyquist); acceptance uses actual
gain/phase through the protected band and measured noise, not the cutoff label. Notch
centers come from prominent peaks in the raw free-step residual spectrum above
the protected band. `notchMaximumPeakCount` limits selected peaks,
`notchMinimumPeakToMedianRatio` requires prominence over the out-of-band median,
and `notchBandwidthToCenterRatios` defines trial widths (at least two measured
spectral bins). A notch's entire nominal stop band must be outside the protected
band. This search does not infer a fixed mechanical vibration frequency across
unmeasured motor commands; every candidate still needs all replay checks.

`measurementFilter` configures even Butterworth low-pass orders, cutoff search resolution,
minimum cutoff-to-useful-band ratio, maximum gain error and maximum added phase.
The protected band extends to three times the larger of fitted bandwidth and
its upper confidence boundary, following the sample-rate audit's identification
ceiling. Defaults of 0.25 dB and 15 degrees are design requirements, not measured
tolerances. Every configured candidate is evaluated; selection maximizes the
worst-window noise headroom while meeting the gain/phase limits. Equal headroom
prefers lower phase lag, then lower order. `minimumNoiseHeadroomFraction` is an
optional additional engineering reserve, disabled by default pending identification
evidence. The 5% total/1% in-band thresholds remain provisional quality targets.
They apply to the established steady sequence;
they are not a confidence bound or proof across independent captures. `Candidates` records predicted ratios, headroom, and acceptance for the
full search; the selected design reports its worst-case ratios and reserve.
Validation prints all candidate orders/cutoffs, stability/DC-gain checks,
gain/phase margins, replay status, worst noise ratios, separate total/in-band
headroom, reserve margin in percentage points and failed conditions. Negative
headroom exceeds the validation limit; a negative reserve margin misses the
additional design reserve. Skipped replay checks are explicitly distinguished
from measured failures.
Non-finite data, missing settled measurements, unresolved spectra and failed
in-band prerequisites cannot be rescued by this filter-design stage. If no candidate
meets every limit, the original clean-signal gate still stops validation.

An accepted candidate generates
`firmware/plants/aeropendulum/aeropendulum_common/src/generated_measurement_filter/GeneratedMeasurementFilter.h`.
The firmware wrapper uses it when present and otherwise bypasses unchanged.
Generated coefficients are checked for stability and unity DC gain; firmware
compilation rejects a mismatched sample rate. Design results, configuration and
captures are saved to the fixed `data/aeropendulum_filter_design.mat` artifact.
`aeropendulumValidation.FilterDesign` contains the design and replay results.
The current run returns with `RequiresFirmwareValidation = true` and `Passed = false`.
Rebuild and deploy firmware, then rerun validation to refit dynamics and verify
fresh steady and dynamic measurements. The stage does not flash firmware.

The complete input vector is built before acquisition, using the same normal
acquisition path as the DC motor. It starts with a 1-second motor-off baseline,
increases by 1% full scale (10 us), includes the exact selected final command,
then returns to motor-off for 1 second. Each powered plateau lasts 0.4 seconds.
There are no intermediate motor-off resets or live command decisions.

Output sanity checks for movement in the expected direction. Reaching or exceeding
the configured excursion angle is accepted; the staircase ends at its selected
command ceiling. Timing defaults live in
`AeropendulumOutputSanityPolicy`, as experiment defaults do in the DC motor
classes. `validation.movementDiscovery`
contains the movement/noise and resting-stability thresholds.

Results are exposed as `outputSanity`, `systemDynamics` and
`aeropendulumValidation`, including `aeropendulumValidation.SampleRateAudit`
and `aeropendulumValidation.NoiseProfile`. The latter includes `Off`, `Free`,
`FreeCapture` (raw data and analysis indices), a summary table and the
shared `Metrics`, `Checks` and `SignalIsClean` results.
`aeropendulumValidation.Repeatability` contains the shared repeatability result.
Validation checks output direction, powered dynamics, noise, filtering and repeatability.

## Open-loop identification

The script follows the DC motor stage order:

1. Plant dynamics: acquire the bounded powered step and fit a delayed,
   underdamped SOPDT model to the filtered output. Its bandwidth drives richness
   checks and its decay-envelope time constant supplies experiment timing. The
   fitted natural frequency and damping ratio seed the nonlinear model's free
   parameters; they are initial guesses, not passive-physics calibration.
2. Equilibria and breakaway: one supervised ascending/descending capture confirms
   movement onset and measures command-to-angle holds relative to hanging rest.
   Missing requested targets are refined with bounded integer-command probes
   inside measured brackets. Refinement checkpoints preserve completed captures.
3. Datasets: reuse `IdentificationDataAcquirer`, as the DC motor does: five
   multi-level APRBS training runs, five swept-chirp validation runs, and five
   slew-limited extrapolation runs used as the independent test set. Frequency,
   duration, APRBS clock and transition timing come from the powered-step fit.
   `AeropendulumIdentificationPolicy` supplies the operating bounds; both those
   bounds and extrapolation bounds stay within configured limits and confirmed
   equilibrium coverage.
   The existing hanging-rest guard runs once before each continuous experiment;
   no rest/pulse/rest sequences are inserted within the excitation. Completed
   captures are saved before filtered-output excursion and response checks.
   Model datasets use command above motor-off and filtered angle relative to the
   powered-step hanging baseline; the original captures remain available.
4. Richness: use the same `DataRichnessAnalysis` as the DC motor. Discover the
   order with `n4sid`/Hankel singular values, then check mean-centered input
   conditioning with twice that order and input power above the fitted bandwidth.
   A FAIL blocks fitting; MARGINAL is retained as a diagnosis. Results and reasons
   are saved in `richness.CheckTable` and `richness.DiagnosisTable`. This input
   richness check does not infer a noise baseline from the start of a continuous
   waveform or require different amplitude ranges across chirp repetitions.
   Output validation remains separate. The discovered linear order guides
   nonlinear candidate complexity over the captured range. Experiment coverage must be established from measured responses
   for both APRBS and chirp excitation.
5. Models: fit the equilibrium-curve ODE, physics-informed NLARX (same or
   doubled input history, with an additional output-history candidate), and Hammerstein-Wiener candidates. Training fits parameters; every accepted model
   must meet `minimumValidationFitPercent` on every validation run. Within each
   family and then across family finalists, paired per-run NRMSE equivalence uses
   the measured repeated-validation spread. Within that band, prefer available
   residual diagnostics and fewer parameters before actual loss and residual
   tie-breakers. Residual correlations are diagnostics, not whiteness guarantees
   for chirps. `BestCandidate`, `FamilyFinalists`, rejected candidates and the
   measured equivalence margin are retained. Independent test data evaluates the
   winner without refitting or reselection. Candidate orders come
   from richness analysis; nonlinear network size and iteration limits are under
   `identification.modelSelection`, matching the DC motor configuration structure.
   Physics-informed NLARX uses `idLinear` on filtered-angle history and delayed
   normalized command and its square. For orders above one, an extra output lag
   also tests filtered-output dynamics without adding nonlinear features. Higher
   output orders grow from a fitted lower-order model with zero initial weight
   on the added lag, preserving its simulated response before refinement.
   The equilibrium staircase remains ODE calibration data; NLARX fits excitation
   and accepted ringdown experiments so long steady calibration holds do not
   dominate its dynamic objective. Validation and test experiments are unchanged.
   Command normalization uses the EOM's motor-off reference and command span.
   Every family searches the sample-delay bins intersecting the step fit's nominal
   95% delay confidence interval, using the training data's sample time. Half a
   sample accounts for nearest-grid quantization; there is no added 1–6-sample
   heuristic. This interval is conditional on the step model, not a guarantee
   across all operating points. Bounds and samples are retained in `modelFit.DelaySearch`.
   EOM candidates preserve the continuous `idnlgrey` plant inside
   `model_fitting.DelayedNonlinearModel`. Its stored `DelaySamples` and `InputDelay`
   apply the same zero-padded transport delay during fitting, comparison,
   simulation and residual analysis, independently for each experiment. Outputs
   are never shifted or cropped; zero prehistory represents motor off in the
   normalized command. The inner physical model is available as `.Plant`.
   Actuator lag and transport delay remain separate. EOM parameters stay free.
   Independent candidates run on a process pool when Parallel Computing Toolbox
   is installed and licensed (parallel execution is always requested). Pool startup
   failure or an existing thread pool falls back to serial execution. No filter
   candidate search is parallelized by this setting. Each specification has a
   deterministic seed (`modelFit.CandidateRandomSeeds`); candidate order and
   ranking do not depend on completion order. Workers receive training and
   validation data only. The selected model is evaluated on held-out test data
   afterward. `modelFit.ExecutionMode` reports the actual execution mode.
6. Uncertainty: compare the best candidate from each family on the same validation
   inputs. `modelUncertainty` reports model-family spread and measured residuals
   over sufficiently excited spectral bins, with per-experiment input/angle ranges.
   Unsupported bins remain NaN. These are empirical discrepancies, not global
   nonlinear frequency responses or certified uncertainty bounds.

The main artifact in `data/` is `aeropendulum_open_loop.mat`. It includes settings,
raw data and analysis. Model outputs follow the DC motor names: `modelFit`,
`candidateRows`, `bestCandidate`, `best_model` and `worst_case_relative_model_error`.
Compare/residual plots support review; model ranking is not automatic acceptance.
Controller design follows model fitting and uncertainty evaluation in the full
pipeline. The dedicated controller-design script reuses the
saved model evidence without acquiring new hardware data.

## Physics and model assumptions

The powered step is fixed at 1130 us and checked against configured actuator
limits by the shared `SystemDynamicsPlanner`. This is an
experiment command, not a predicted angle bound. Live equilibrium supervision
and controller protection use the filtered angle and configured excursion limits.

The grey-box EOM uses angle, angular rate and actuator-induced acceleration:

```
v = (command - motorOff)/commandSpan
effective = max(0, v - deadband)
targetAcceleration = gravityGain*direction*(v > deadband) ...
    * (onsetRatio + linearRatio*effective + quadraticRatio*effective^2)
angleAcceleration = -gravityGain*sin(angle) - damping*angularRate + actuatorState
actuatorStateRate = (targetAcceleration - actuatorState)/tau
```

The fitted powered-step dynamics seed gravity and damping. Equilibrium holds
calibrate the actuator characteristic using the measured arm angle. Models use
angle relative to the capture's pre-pulse median and command above motor-off,
with zero initial states.
Viscous damping and first-order actuator dynamics are approximations; review
residuals and measured coverage before extending the operating range.

## Manual movement check and tests

Keep the rig still during sensor startup: after 500 ms settling, it estimates
gyro-X bias over one second. Initialization fails if the calibration detects
excessive angle change, non-gravity acceleration magnitude or gyro variability.
Pitch fusion uses explicit +/-2 g and +/-250 deg/s ranges, a 0.5 s correction
time constant, wrapped angular errors and accelerometer reinitialization after
read gaps longer than one second. Sensor ODR remains 100 Hz; freshness handling
is unchanged.

`run_aeropendulum_motor_off_check` plots pitch during manual motion while sending
only the configured motor-off command. Hold hanging still for the first two seconds
to establish the fixed baseline, then rotate slowly, release gently and observe
return and drift. The filtered channel drives the relative-angle display; the
sensor channel before the measurement filter is diagnostic and may already include
sensor fusion. STOP AND SAVE or closing the window saves the capture in `data/`;
the session is limited to 120 seconds. This check has no motor-command slider.

For offline model experiments, run `run_fit_aeropendulum_models` after path setup.
It reads `data/aeropendulum_fitting_datasets.mat`; it never acquires hardware data.
When the saved candidate archive is available, the temporary workbench refines
three successful piecewise Hammerstein models and one quadratic Hammerstein model
in a process pool. Completed refinements are checkpointed individually and reused
only when the dataset, archive and workbench source match. The original datasets
remain unchanged. Results are saved to `data/aeropendulum_model_fitting.mat`.

The archived research fits use anti-aliased copies at 300/7 Hz. This retains over
ten samples per cycle at the step-derived identification ceiling. The saved
`preprocessing` records both sample times; the resulting model is not a 300 Hz
firmware model. Research selection minimizes validation error with zero practical
equivalence allowance, while reporting repeated-run spread separately. This
temporary policy does not change production selection. Test data is evaluated
after selection and must not be used to tune the next search.
The archive also retains exploratory shorter delays prompted by `delayest` on
training data (one sample at the reduced rate). Those hypotheses are outside the
motor-off step's delay interval; a good fit there does not establish the physical
transport delay. Candidate-generation scripts are retained in the archive's
`sources` field for provenance.

The plant uses `open_loop/scripts/` for entry points and `open_loop/classes/`
for active acquisition/analysis. The EOM stays at the plant root for `idnlgrey`.
Run hardware-free regression tests with `runtests('tests/aeropendulum')` after setup.

Free-step noise captures retain three consecutive settled analysis windows. Each
window spans at least three cycles at the upper-confidence bandwidth; the powered
hold includes the fitted settling time before those windows. Existing captures
are reused only when long enough. `NoiseProfile.FreeWindowSummary` reports each
window's time after the step, mean, RMS, in-band RMS, drift and spectral resolution
to distinguish decaying oscillation from persistent variability. All windows remain
in the diagnostics, with `UsedForSteadyNoise` marking the
selected sequence. `validation.noiseProfile.steadyWindow` requires stable mean,
drift and RMS across a final consecutive sequence (at least two windows). The
earliest qualifying suffix is used; isolated quiet middle windows do not qualify.
If no sequence stabilizes within the configured window cap, validation stops before filter design. Filter replay
locks the captured operational output's selected indices; each candidate must
remain stable on that same interval and cannot shorten it to improve its score.

### Controller alignment audit — 2026-10-29

The controller pipeline follows the DC motor sequence: development-data tuning,
family finalists, robustness evaluation, deployment checks, and code generation.
Only development finalists undergo robustness and generation. Model fitting and
controller evaluation share `execution.run_candidates` for process-worker
timeouts and checkpoint callbacks. MATLAB futures own the worker queue and
report running duration; queued time is excluded from execution limits.
`execution.CandidateCheckpoint` stores shared model/controller outcomes;
workers do not receive held-out test data.

Simulink owns world simulation through native grey-box, NLARX and
Hammerstein–Wiener blocks. NLARX input delay is factored into a native Delay block
and removed from its input-regressor lags, preserving the identified response
while exposing causality to the scheduler. No extra delay is introduced.
Algebraic loops are errors, so an implicit instantaneous feedback loop cannot
silently enter controller qualification.
Physics-regressor functions embed their normalization constants so native blocks
can generate them without captured workspaces.

The observer uses MATLAB `extendedKalmanFilter` for prediction, correction and
covariance updates. Its existing discretized plant Jacobian is retained; this
migration does not claim improved estimator tuning. MATLAB Coder generates the
controller and estimator; the handwritten C implementation is removed. Firmware
consumes `generated_controller` regardless of controller family. Shared PID
code-generation ports and adapter arguments use `output`.
The controller code-generation entry reserves the ESP32 Wi-Fi library's
`xswap` symbol to prevent a linker collision with generated linear-algebra code.

The MPC candidate uses Model Predictive Control Toolbox `nlmpcMultistage` with
native C/GMRES single shooting. Its state callback reuses the identified delayed
predictor through an Euler rate `(nextState-state)/Ts`, preserving its sampled
transport delay and actuator dynamics. Stage costs track the governed angle/rate preview and equilibrium
input target, with a soft angle penalty. Native input and slew constraints are
backed by hard projection and integer command quantization. Failed/nonfinite
solves latch motor-off; projected moves return a suboptimal status.
`nlmpcmoveCodeGeneration` supplies the optimizer and persistent warm starts in
simulation and generated C. Simulink uses a cached native MEX solver kernel;
parity verification retains an independent interpreted MATLAB reference. MPC
commands must agree within one ESC microsecond quantum; inverse dynamics must
match exactly. Prediction horizons remain pipeline candidates, with
five Krylov iterations per update by default. Development tuning, independent
robustness checks and deployment gates apply to MPC and inverse dynamics.
The standard SQP formulation was replaced because its generated workspace
exceeded the ESP32 memory budget. Code generation disables dynamic allocation,
sets a 512-byte generated automatic-buffer budget per function, and keeps wrapper
state copies in static storage. An ESP32 build establishes compile/link
feasibility; numerical parity, full tracking/robustness and target timing/memory
checks still determine deployment readiness. Changes to controller construction
invalidate previous checkpoints and target benchmarks.
The onboard fixed-step predictor, nonlinear scenarios and plant-specific
deployment checks remain intentional differences from the linear DC motor.
Verification firmware remains actuator-disabled until deployment checks pass.

Equilibrium hold and target tables remain in saved acquisition results, but are
not dumped to the console. Live progress and acquisition summaries remain.

### Open-loop workflow ownership

The active plant folder contains 14 classes. Entry scripts pass the literal 1130 us step
to the shared planner; output sanity owns its staircase capture; noise acquisition owns
adaptive holds and dynamic trials; noise analysis owns steady-window selection.
The equilibrium map owns target refinement while its acquisition class owns live
capture state. Model fitting owns initialization and candidate construction.
Policy subclasses remain separate where they implement shared plant interfaces.
Unused standalone deadzone and passive-decay workflows have been retired.

The equilibrium ODE is seeded directly from powered-step dynamics and training
holds. There is no intermediate command-polynomial model. Noise acquisition
uses the adaptive stationary-hold workflow; the obsolete fixed-length path is
removed. Custom MATLAB code remains for plant policies, experiment supervision,
controller laws and target-compatible fixed-step prediction. Native MATLAB tools
own model estimation, world simulation, covariance updates and code generation.

Aeropendulum identification and controller-design MATLAB code lives under
`sys_id/plants/aeropendulum`.
Plant classes under `open_loop/classes` own this plant's controller equations,
tuning, robustness scenarios and limits, deployment requirements and firmware adapter.
Shared nonlinear scenario execution, checking and reporting live alongside their
linear counterparts in `+controller_design/+robustness`. Target benchmark and
numerical-parity gates are shared by `NonlinearControllerDeploymentReadinessChecker`;
`+controller_design/+codegen/MatlabControllerCodeGenerator` owns embedded C export.
Plant-specific equations, reference coverage and actuator authority stay here.
The main scripts coordinate class-based stages. Tuning and robustness call
MATLAB `sim` on `Simulink.SimulationInput` directly. `AeropendulumModelBuilder.build_model` prepares
the nonlinear plant/controller model and reads its logged response.
The required Simulink/Coder entry functions live beside the plant EOM.
The angle-reference client lives in `control/plants/aeropendulum/scripts`,
following the DC motor reference-client layout. Offline design runs from the
plant's `open_loop/scripts`.

The open-loop workflow discovers equilibria before fitting dynamics. Its initial
staircase allows 5 seconds for settling and three 1-second stability windows per
level, including levels before movement is detected. The dynamics step command
is interpolated between adjacent stable ascending holds at half the configured
maximum excursion, rounded to whole microseconds. Missing coverage stops the
workflow rather than extrapolating. The fitted timing is then used for equilibrium
refinement and identification.

Movement detection and equilibrium stability use the filtered motor-off baseline's
robust noise scale multiplied by `minimumResponseToNoiseRatio`. This threshold is
frozen per capture for movement detection. Powered equilibrium stability also
uses local vibration estimated after removing each window's fitted linear drift;
drift, mean changes and span must pass that noise envelope. Reference return and
refinement reference shifts use the configured hanging-rest tolerance.
`maximumRestSpanDegrees` remains an explicit baseline acceptance requirement.
There is no fixed minimum movement angle. Without sensor-resolution metadata,
noiseless captures use a numerical precision floor rather than an assumed sensor
resolution. Target-angle accuracy remains a separate experiment requirement.

Controller design resolves dimensional tuning settings from `systemDynamics`:
filtered baseline noise sigma supplies observer measurement variance and simulated
measurement noise; bandwidth factors scale the measured bandwidth, capped by
`1/(delay + controller period)`; MPC horizons cover delay plus configured fractions
of measured settling time. Reference holds cover the largest development or
validation transition at the configured rate/acceleration, plus settling and delay.
The dimensionless bandwidth factors and horizon fractions remain search policy in
config. Resolved settings and measured dynamics are saved in controller results
and included in checkpoint signatures; saved-data design requires `systemDynamics`.
These values initialize the search; robustness and deployment gates still decide
whether a resulting controller is acceptable.

`run_validate_aeropendulum` uses the equilibrium map saved in
`data/aeropendulum_open_loop.mat` to select the same full-excursion step as the
identification workflow. It stops before acquisition if the map is missing or
cannot provide stable ascending coverage; validation records the map used.

The open-loop script exposes controller stages 8–11 explicitly through
`AeropendulumControllerTuner.tune`, `AeropendulumControllerRobustness.evaluate_candidates`,
`AeropendulumDeploymentReadinessChecker.evaluate_candidates`, and
`AeropendulumControllerCodeGenerator.generate_selected`. Each stage saves
`controller_design.mat`, and the scripts append the stage result to the open-loop
capture. Readiness includes verification builds when enabled; firmware staging
and qualified generation occur in stage 11. There is no separate function-based
design coordinator. `AeropendulumModelBuilder` owns Simulink model construction.

`AeropendulumEquilibriumRefinement.run` owns targeted probe retries, evidence
persistence and checkpoint resumption. `AeropendulumEquilibriumMap` retains filtered-output analysis and map lookup;
staircase planning and live sequencing stay in
`AeropendulumEquilibriumAcquisition`. Runnable scripts orchestrate these classes.

Identification acquisition uses the shared `IdentificationDataAcquirer` directly,
with `AeropendulumIdentificationPolicy` selecting mapped experiments.
`AeropendulumIdentificationDataset` prepares acquired data: training-only
calibration augmentation, hanging/motor-off coordinates, measured coverage and
excitation-only richness views. An optional shared-acquirer capture observer
persists each recording before validation, preserving evidence on failure.

Model fitting is orchestrated in stage 6 of `run_aeropendulum_open_loop`: it
prepares equilibrium calibration and measured delay candidates, creates the
checkpoint and invokes the shared `model_fitting.NonlinearModelComparison`.
`AeropendulumModelCandidates` defines only plant-specific candidate structures
and source identity; it does not run a separate fitting pipeline.

Noise acquisition mechanics are shared in `NoiseProfileAnalysis.acquire_adaptive`
and `acquire_dynamic`. The original fixed-duration `run` path remains available.
Adaptive acquisition accepts a stationarity assessment callback returning
`SteadyState.Established`, `Reason` and `Diagnostics`; aeropendulum supplies that
assessment through `NoiseProfileAnalysis.acquire_hold`. Hanging-rest
checks remain in the plant validation workflow.

`AeropendulumNoiseProfilePolicy` selects motor-off/free-step levels and the hold
profile. Shared `NoiseProfileAnalysis` owns capture reuse, stationary-window
selection, free-step analysis, summaries and plotting. Validation uses
`run_free_step`; the DC motor fixed-duration `run` path is unchanged. Shared
window summaries use output-neutral columns (`MeanOutput`, `RmsNoise`,
`InBandRms`, `DriftSpan`) in the configured primary output units.

Mapped output-sanity staircases use shared `OutputSanityAnalysis` with
`AeropendulumOutputSanityPolicy` supplying the step ceiling, response direction,
baseline calibration and timing. The default shared staircase is unchanged.
Equilibrium discovery owns its independent discovery timing settings.

Repeatability uses shared `TwoToneRepeatabilityPolicy` for both plants. Aeropendulum
supplies the mapped step ceiling and motor-off reset command; DC motor uses the
configured full input range and zero reset. Plant-specific repeatability policy
classes are no longer needed.

Rest verification uses shared `acquisition.BaselineGuard`. The plant supplies the
allowed filtered-output span/baseline offset in native units and the wait budget.
The guard freezes the first accepted session baseline and blocks later captures
until output is stable near that same reference. Angle diagnostics print both
° and rad; other outputs use their configured units.

All plant-specific controller-design classes live under `open_loop/classes`,
with `Aeropendulum` prefixes, following the DC motor plant layout. There is no
plant controller package folder. Required MATLAB EOM, Simulink and Coder entry
functions remain at the plant root; shared infrastructure stays in
`+controller_design`. Reference-client scripts remain under `control/plants`.

Stage 1 explicitly plans, captures, saves, validates and analyzes the equilibrium
experiment in the main script. `AeropendulumEquilibriumAcquisition.plan` owns the
staircase plan; `AeropendulumEquilibriumRefinement.probe_plan` owns follow-up probe
plans. `AeropendulumEquilibriumMap` has no acquisition or persistence wrapper.
Rejected-capture evidence is saved before the main script's acceptance checks.

DC motor output validation, mapped sanity checks and aeropendulum equilibrium
experiments share `signals.StaircaseInput` for command expansion and hold bounds.
Its observed-hold helper recovers complete plateaus from echoed commands.
`PlateauAnalysis` supplies common median, robust sigma, mean, span and fitted-drift
statistics to DC motor validation and equilibrium analysis. Experiment timing,
reference interpretation and live angle supervision remain plant choices.

Reusable controller mechanics live in shared classes: `ControllerCandidateSelection`
selects development finalists per family and ranks deployment evidence;
`robustness.ControllerResponseMetrics` calculates unit-neutral scores;
`ReferenceGovernor` shapes scalar references. MATLAB Coder build/replay comparison
is shared by `codegen.MatlabControllerCodeGenerator.verify`; plant code supplies
entry arguments, reset expectations, reference updates and command tolerance.
Identification offsets, training-only augmentation, trimming and coverage use
shared `IdentificationDataset`. Recorded free-step filter replay uses
`measurement_filtering.RecordedStepFilterDesignPolicy` with an explicitly selected
diagnostic source and a frozen operational interval. Plant laws, protection,
measured coverage and authority checks remain local.

Equilibrium analysis separates three checks: motor-off noise determines movement
detection; detrended within-window powered vibration determines each powered
hold's stability envelope (with the frozen baseline floor); the configured rest
tolerance determines acceptable hanging-reference return. Linear drift is removed
only for noise estimation and is still tested independently. `StabilityLimitDegrees`
in the hold table records the applied envelope. Powered noise acceptance remains
part of the separate validation workflow.

The open-loop workflow has a dedicated stage 3 for automatic ring-down releases.
Each trial drives to a stable ascending-map command, verifies settling near the
release angle using filtered output, then switches to motor-off. Nominal targets
are one quarter, one half and three quarters of the excursion ceiling; the lowest
target is raised to the minimum stable powered equilibrium if necessary. Missing
coverage, failed settling and excursion violations reject the trial; no manual
positioning or confirmation is requested. Full powered/shutdown captures are saved
before validation. Mechanical fitting uses only the subsequent motor-off interval,
excluding measured input delay and the first oscillation after shutdown to reduce
spin-down contamination. This exclusion is not independent proof that residual
thrust is absent; held-out trajectory checks remain required.

The first two releases train mechanical `idnlgrey` candidates; the third is held
out. Each capture must contain three significant positive and two negative extrema
above frozen stationary baseline noise. Fits start at measured turning points to
exclude the powered release transition. Viscous, viscous plus smooth Coulomb, and viscous
plus quadratic-drag laws are compared on the held-out release. The existing
noise-to-response RMS requirement gates the best mechanical candidate. Ringdown
fits the same equilibrium ODE with zero actuator forcing. Accepted gravity, damping
and supported friction coefficients initialize the powered ODE, and the two training releases
are added only to model training (including NLARX). The held-out release is not
appended to training, and richness still uses the original excitation experiments.
Accepted friction terms remain available for refinement during powered fitting
and are used by controller prediction and generation. These characterize filtered-output mechanics. Physical inertia requires
measured mass and pivot-to-COM distance and remains unavailable without them.
Insufficient releases are saved and leave powered-step initialization in place.

Simulation and code generation share `AeropendulumController.step` for reset,
controller-family dispatch, quantization and fault classification. The Simulink
S-function adapter only schedules that update, stores its state and logs the
returned diagnostics. The Coder entry function only exposes the same update and
sets generated C type names. Host parity replay calls the same class method.
Simulation update timings include quantization and fault handling. DC motor uses
the native Simulink PID block and generates that block's implementation.
