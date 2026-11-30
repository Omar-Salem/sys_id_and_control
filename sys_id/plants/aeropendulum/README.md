# Aeropendulum system identification

Aeropendulum plant modelling, model validation and future stability/control work are nonlinear-only. The active path does not use plant linearization, linear process fits, N4SID/balanced reduction, linear delay estimates, Bode plots or linear-controller qualification. Controller design/generation is deferred.

Powered discovery fits the full sine-gravity/cosine-torque recurrence with actuator lag and discrete delay against recorded filtered measurements. Accepted nonlinear passive ringdowns supply the mechanical coefficients. Delay bounds are nominal nonlinear profile-fit bounds, conditional on the fitted gain/lag and the stated residual assumptions. The shared `Tau` field is a conservative settling-time design scale; the shared bandwidth fields carry inverse nonlinear rise time as an excitation reference, not an LTI -3 dB bandwidth. Their timing envelopes are conditional delay-profile envelopes, not full parameter uncertainty bounds or stability guarantees.

The passive fitted ODE has the model-only energy function `E = omega^2/2 + g*(1-cos(theta))`, with `dE/dt = -d*omega^2`. For fixed positive damping/gravity, `abs(theta)<pi` and `E<2*g`, LaSalle's invariance argument establishes asymptotic stability of that unforced model. This does not certify the powered NLARX, sensor fusion, the physical apparatus under model uncertainty, or a controller. Nonlinear simulation scenarios remain empirical evidence.


The INA226 logs `busVoltageVolts` (V) and `currentMilliamps` (mA) alongside the applied ESC command and angle on each configured sampling tick. The thrust stand inherits the same electrical configuration from `firmware/plants/aeropendulum/config.json` (SDA 21, SCL 22, address `0x40`, 8 A, 0.01 ohm shunt). Both use continuous 1100 microsecond bus/shunt conversions with 16-sample averaging. Electrical registers update about every 35.2 ms even though telemetry is currently logged at 200 Hz; repeated values are expected, and sequential register reads are not simultaneous ADC conversions.

Open-loop packets contain filtered pitch first, raw diagnostic pitch second, then averaged bus voltage and current. Electrical channels are saved in the existing raw-run `y` matrix using the configured output names. Bus voltage and current have `signalType: direct`, with `signalRole: disturbance` and `signalRole: auxiliary` respectively; both are filtered measurements. These roles keep them outside primary angle response/protection checks while admitting them to the explicit joint identification dataset. Raw pitch remains `signalType: fused` with `signalRole: diagnostic` and is excluded from all fitting datasets. Invalid INA226 reads stop the ESC. Rebuild/upload firmware and use the current MATLAB configuration together; existing angle-only captures do not contain electrical measurements and must not be treated as paired electrical evidence.

Signal derivation and use are independent: `signalType` is a `config.OutputSignalType` enum (`Direct`, `Differentiated` or `Fused`), while `signalRole` is a `config.OutputSignalRole` enum (`Operational`, `Diagnostic`, `Disturbance` or `Auxiliary`). Role selects operational checks and model channels; a direct, differentiated or fused signal can independently be diagnostic. Both BMI160 pitch channels are `Fused`; downstream measurement filtering does not change that derivation. JSON labels are parsed at load time, and canonical text is emitted at configuration/wire boundaries.

The existing identification workflow now builds one dataset directly in the shared acquirer: commanded actuator channels plus configured `disturbance` channels are model inputs; primary filtered responses plus `auxiliary` channels are model outputs. `diagnostic` channels never enter fitting data. Aeropendulum preparation changes only the command/angle origins; bus voltage and current keep their physical units.

The existing bounded physics NLARX model and candidate search fit angle/current together from command/voltage. Native regressor usage keeps the angle's passive-mechanics coefficients fixed and gives current its own dynamic equation. Voltage-independent and voltage-dependent candidates share the same inputs/outputs, checkpoints, validation and held-out test path. Their input/output delay matrices come from the shared measured-delay search. No separate electrical pipeline, model file or sensor lag compensation is used.

All channels are fitted at the logging sample rate; an angle-only bandwidth estimate is not used to decimate current or voltage. Training-derived voltage scaling and per-output loss weights are stored with the model; predictions remain in physical units. `best_model`, `modelFit`, `identification` and `fittingData` remain in `data/aeropendulum_open_loop.mat`. The current model is a predicted output, not a future measured input supplied during simulation. Existing closed-loop firmware must be regenerated/adapted before deploying this new two-input/two-output model; this identification change does not upload a controller.

A model input without resolved recorded variation fails before order discovery, and the shared joint-input richness checks must pass before fitting. Both outputs must pass validation and held-out test thresholds. Missing captures fail explicitly; no substituted electrical data or voltage law is generated. Predicted performance remains limited to recorded excitation and supply conditions.

Closed-loop telemetry uses CLA2: uint32 microsecond timestamp, uint16 applied ESC command, then float32 filtered elevation (rad), bus voltage (V) and current (mA), all little endian (18 bytes). The updated angle-reference client displays voltage/current and saves the timestamped capture in `data/aeropendulum_closed_loop.mat`, including partial captures on stream failure. The controller continues to use filtered angle; electrical measurements provide recorded context for assessing supply-dependent thrust before changing the model.


From the repository root in MATLAB, run `setup_sys_id_paths`, then
`validate_aeropendulum` or `run_aeropendulum_open_loop`.
Control System Toolbox, System Identification Toolbox and Signal Processing
Toolbox are required.
Use the aeropendulum open-loop firmware with its matching plant configuration.
Firmware reports `filteredPitchAngle` as the primary measurement and
`rawPitchAngle` as a diagnostic, both in radians, matching the DC motor velocity output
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
`AeropendulumBaselineGuard` acquires ordinary two-second motor-off blocks and uses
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

1. Step dynamics uses the same incremental protected discovery as open-loop
   identification, starting `safeStep.thrustDeadzoneStartMarginUs` (20 us)
   above the thrust map's deadband upper command. The first powered-stage log is
   `Protected dynamics step 1/...`.
   Quiet commands end early; movement or fit rejection requires hanging rest
   before the next increment. Stop at the first accepted powered-step fit. Protection
   and transport failures stop discovery without increasing the command.
   Attempts and the accepted result are saved in
   `data/aeropendulum_validation_dynamics.mat`; the accepted command also drives
   repeatability validation. The shared planner supplies the step timing.
   Accepted nonlinear motor-off ringdowns are required first. The powered fit
   retains sine gravity and cosine torque throughout its sampled recurrence;
   actuator gain/lag are fitted for each discrete-delay candidate. No linear
   process model or frequency-response approximation is constructed.
   Output sanity checks the accepted capture for finite values, spikes and response
   direction, then runs the supervised equilibrium staircase from the first resolved
   thrust command. Settled filtered angles must increase with command within measured
   noise limits on each branch; linear proportionality is not required.
2. Sample-rate audit: reuse the shared audit against the fitted model before
   noise profiling. Acquisition already checks timestamps and sample-period
   tolerance. This audit checks plant-dynamics resolution; it does not establish
   that motor vibration is free of aliasing. Verify the BMI160 output rate and
   filter settings before vibration measurements.
3. Noise profile: reuse the motor-off baseline and settled powered-step samples
   from stage 1 when its powered tail contains the required analysis window.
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
   surround active commands across the measured safe equilibrium-map envelope.
   The calibration must
   cover the configured actuator range and measure zero thrust at motor-off. Resets
   use fitted settling time, and the rest guard runs before every trial. Trial
   count, cycle coverage and the dynamic noise limit belong to
   `validation.noiseProfile.dynamic`. Time-local robust residuals across these
   unaligned trials measure response variation without treating the commanded
   plant response itself as noise. These are independent of repeatability data.
4. Filter design: when either steady or dynamic noise profiling fails, replay
   raw diagnostic channels from the noise-profile step and dynamic trials. Each
   full acquisition is filtered independently, including reset periods, using
   firmware initialization and single-precision coefficients. Candidates must
   pass steady and dynamic noise limits and gain/phase constraints. Dynamic
   residual spectra also contribute notch candidates. Candidate reports include
   dynamic noise headroom. Reduced RMS does not demonstrate correction of bias,
   aliasing or performance outside the captured operating conditions.
5. Repeatability: after noise profiling and filter validation pass, the shared
   `RepeatabilityAnalysis` acquires five fresh identification chirp runs across
   the measured operating envelope, using identification's duration, motor-off
   baseline and powered preparation. Each run must match the mean of the other
   runs at the configured minimum validation fit, using the shared normalized-error
   check. It also enforces its 5% limits on robust scatter and the worst trial's
   P95 deviation immediately. Its captures are never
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

Output sanity reuses `AeropendulumEquilibriumAcquisition` for dynamics-based hold
timing, live angle protection and motor-off return. It requires at least two stable
powered measurements with a resolved response span and a stable hanging reference.
Each settled hold must agree with the capture's discovered response direction.
Noise intervals must remain consistent with all earlier holds in the same branch;
a cumulative reversal or crossing to the opposite side of hanging stops acquisition
at motor-off. Saved equilibrium analysis applies the same checks. Plateaus and
noise-sized changes remain valid.
Evidence is saved before acceptance checks to `data/aeropendulum_output_sanity.mat`.
Dynamic noise and repeatability excitation use the measured safe ascending command
envelope, including coverage above the initial accepted dynamics step. Dynamic noise
acceptance checks both robust ensemble scatter and the worst trial's P95 absolute
residual from the ensemble median. Repeatability also rejects any trial with P95 absolute deviation above the existing
5% response-span acceptance limit. Peak deviations remain diagnostic.

Results are exposed as `outputSanity`, `systemDynamics` and
`aeropendulumValidation`, including `aeropendulumValidation.SampleRateAudit`
and `aeropendulumValidation.NoiseProfile`. The latter includes `Off`, `Free`,
`FreeCapture` (raw data and analysis indices), a summary table and the
shared `Metrics`, `Checks` and `SignalIsClean` results.
`aeropendulumValidation.Repeatability` contains the shared repeatability result.
Validation checks output direction, powered dynamics, noise, filtering and repeatability.

## Open-loop identification

Powered command-to-angle discovery uses `AeropendulumStepResponseFitter` with
accepted nonlinear ringdown mechanics, an actuator state and a discrete delay.
Pure time-domain shape checks are shared through `StepResponseAnalysis`;
there is no dependency on a linear process-model fitter.

Direction is observed separately for each equilibrium capture and each manual
ringdown release. Reported direction is evidence from that capture, not a saved
configuration value used to orient later experiments. Signed filtered angle is
preserved for mechanics and identification; protection uses absolute excursion.

The first stage is guided motor-off ringdown discovery, mechanical fitting and
held-out validation. The subsequent powered stages follow the shared plant pattern.

1. Plant dynamics: skip commands at or below the validated thrust map’s deadband upper
   command, then apply increasing command steps from motor-off, confirming hanging
   rest before every attempt. Reuse the shared step planner and acquisition dataset;
   fit second-order arm dynamics in series with an effective actuator lag and delay. An unresolved response or powered-step quality rejection advances
   to the next command after hanging rest; protection, transport and other failures stop acquisition.
   Every attempt is saved before fitting. Stop increasing once powered-step passes.
2. There is no separate deadzone acquisition stage or additional powered-command
   margin. Equilibrium mapping starts at the accepted dynamics-step command and
   uses the shared settled-window checks and command-step policy.
   Mapping is one protected live capture with ascending and descending holds within
   the configured excursion ceiling, retaining measured plateaus within noise limits.
   Excitation uses command coordinates without inverting the angle response;
   at least two distinct measured commands are required.

3. Datasets: reuse `IdentificationDataAcquirer`, as the DC motor velocity does: five
   multi-level APRBS training runs, five swept-chirp validation runs, and five
   slew-limited extrapolation runs used as the independent test set. Frequency,
   duration, APRBS clock and transition timing come from the powered-step fit.
   `AeropendulumIdentificationPolicy` supplies the operating bounds; both those
   bounds and extrapolation bounds stay within configured limits and confirmed
   equilibrium coverage. Every training run uses the shared broad APRBS across the full measured
   command envelope, with distinct sequences.
   The existing hanging-rest guard runs once before each continuous experiment;
   no rest/pulse/rest sequences are inserted within the excitation. Completed
   captures are saved before filtered-output excursion and response checks.
   Model datasets use command above motor-off and filtered angle relative to the
   powered-step hanging baseline; the original captures remain available.
4. Richness: use the shared `DataRichnessAnalysis.assess_inputs` path for the
   declared nonlinear regressor history. It checks mean-centered input excitation,
   joint-input rank/conditioning and frequency coverage without fitting an order
   model. `pexcit`/matrix rank here assess recorded inputs; they do not produce a
   linear plant approximation. A FAIL blocks fitting, and MARGINAL remains visible.
   Check tables and diagnoses are saved in the main artifact. Nonlinear parameter
   fitting and held-out validation determine whether the retained structure is useful.
5. Models: use the existing bounded physics-informed native `idnlarx` path to
   fit filtered angle and current together from command and measured voltage.
   Voltage-independent and voltage-aware candidates share one dataset contract,
   checkpoint search, validation and held-out test path. The shared nonlinear validation
   search refines input/output-specific delay matrices from the nonlinear probe bounds,
   including wider candidates bounded by the observed settling interval.
   All channels retain the logging rate; angle-only bandwidth does not determine
   an electrical-channel decimation factor.

   The arm recurrence retains fixed kinematics, damping and sine gravity from
   accepted motor-off ringdowns. Its existing powered damping, torque, memory and
   bounded angle/rate terms remain, with an additional fitted voltage correction.
   Current has its own autoregressive equation with calibrated command and voltage
   regressors. Voltage coefficients are fixed to zero in the baseline candidates.
   Native regressor usage keeps the two output equations separate; loss weighting
   uses training output scales. Predictions keep their physical units.

   The accepted static thrust PCHIP remains embedded in the model and recorded
   commands are range-checked. Simulation-focused continuation retains the
   existing mechanical parameter constraints. Voltage centering/scaling and
   angle/rate scales are learned from training only. These fitted corrections do
   not establish behavior outside the recorded command, voltage or frequency range.

   Every validation run and both predicted outputs must meet
   `minimumValidationFitPercent`. The selected model must also pass the held-out
   test threshold. Test captures do not fit coefficients or select candidates.
   No interpolation or alternate electrical artifact is used; the selected model
   and its measured delay evidence are saved in the main open-loop artifact.
6. Voltage-independent and voltage-dependent finalists are reported through the
   existing nonlinear comparison. Their comparison is predictive evidence within
   the captured supply conditions, not a causal voltage law or a formal uncertainty
   bound. Fresh independent captures are required for confirmation.

The main artifact in `data/` is `aeropendulum_open_loop.mat`. It includes settings,
raw data, `modelFit`, `best_model` and `fittingData`. Candidates and the selected
candidate are in `modelFit.Candidates` and `modelFit.BestCandidate`. The entry script
returns these fields in `result`, alongside the shared stage and failure status.
Compare/residual plots support review; model ranking is followed by the existing
independent test acceptance gate. Controller design is not implemented by this
identification workflow; model acceptance does not establish deployment readiness.

## Physics and model assumptions

Mapped step selection uses the lowest measured equilibrium-map angle,
interpolated from stable ascending holds and checked against
configured actuator limits by `SystemDynamicsPlanner`. This is an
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
Historical archive records may contain linear delay estimates. They are not part
of the active nonlinear-only workflow and cannot qualify its current model or a
future controller. Candidate source snapshots are retained for provenance.

The plant uses `open_loop/scripts/` for entry points and `open_loop/classes/`
for active acquisition/analysis. The EOM stays at the plant root for `idnlgrey`.
Aeropendulum regression tests require recorded aeropendulum hardware experiments.
The fabricated-data tests have been removed; DC motor velocity captures do not establish
aeropendulum validation coverage.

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

The controller pipeline follows the DC motor velocity sequence: development-data tuning,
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
deployment checks remain intentional differences from the linear DC motor velocity.
Verification firmware remains actuator-disabled until deployment checks pass.

Equilibrium hold and target tables remain in saved acquisition results, but are
not dumped to the console. Live progress and acquisition summaries remain.

### Open-loop workflow ownership

Entry scripts pass the mapped target-excursion step
to the shared planner; output sanity owns its staircase capture; noise acquisition owns
adaptive holds and dynamic trials; noise analysis owns steady-window selection.
The equilibrium map derives identification targets from measured holds while its
acquisition class owns live capture state. Model fitting owns initialization and candidate construction.
Policy subclasses remain separate where they implement shared plant interfaces.
Manual passive decay is a guided stage in the main open-loop workflow.
Arm-response discovery reuses the protected dynamics steps; there is no separate
deadzone acquisition stage.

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
following the DC motor velocity reference-client layout. Offline design runs from the
plant's `open_loop/scripts`.

The open-loop workflow fits powered-step dynamics using incremental steps above the calibrated
thrust deadband, within configured actuator limits. Each capture uses live
filtered excursion protection and starts from guarded hanging rest. The accepted
dynamics-step command supplies the mapping floor; the accepted fit supplies
equilibrium experiment timing.

Movement detection and equilibrium stability use the filtered motor-off baseline's
robust noise scale multiplied by `minimumResponseToNoiseRatio`. This threshold is
frozen per capture for movement detection. Powered equilibrium stability also
uses local vibration estimated after removing each window's fitted linear drift;
drift, mean changes and span must pass that noise envelope. Reference return
uses the configured hanging-rest tolerance.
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

`run_validate_aeropendulum` discovers its powered step using the validated
thrust-map deadband and protected incremental dynamics steps. It does not
require a prior equilibrium map.

The open-loop script exposes controller stages 8–11 explicitly through
`AeropendulumControllerTuner.tune`, `AeropendulumControllerRobustness.evaluate_candidates`,
`AeropendulumDeploymentReadinessChecker.evaluate_candidates`, and
`AeropendulumControllerCodeGenerator.generate_selected`. Each stage saves
`controller_design.mat`, and the scripts append the stage result to the open-loop
capture. Readiness includes verification builds when enabled; firmware staging
and qualified generation occur in stage 11. There is no separate function-based
design coordinator. `AeropendulumModelBuilder` owns Simulink model construction.

`AeropendulumEquilibriumMap` owns filtered-output analysis and map lookup;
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
checkpoint and invokes the shared `model_fitting.non_linear.NonlinearModelComparison`.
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
`run_free_step`; the DC motor velocity fixed-duration `run` path is unchanged. Shared
window summaries use output-neutral columns (`MeanOutput`, `RmsNoise`,
`InBandRms`, `DriftSpan`) in the configured primary output units.

Mapped output-sanity staircases are owned by plant-local
`AeropendulumOutputSanityPolicy`, including capture, response direction, baseline
calibration and timing. Shared `OutputSanityAnalysis` retains its generic
validation path.
Output direction is discovered from a filtered displacement exceeding the baseline
movement threshold and saved as `OutputDirection`; it is not a fixed mounting sign.
Staircase holds must remain consistent with the first resolved direction. Validation
uses the measured step displacement and checks that the fitted gain has the same sign.

Equilibrium discovery owns its independent discovery timing settings.

Aeropendulum and DC motor velocity reuse their identification policies for
repeatability chirps, operating bounds and preparation. Both use the shared
leave-one-run-out fit qualification. Aeropendulum's independent dynamic noise
captures retain bounded two-tone excitation for filter design. Standalone
calibration checks without an identification model retain their explicit two-tone,
response-span qualification.

Rest verification uses plant-local `AeropendulumBaselineGuard`. The plant supplies the
allowed filtered-output span in native units and the wait budget.
The guard checks for stable motor-off output and refreshes the baseline and noise
estimate from each accepted capture; displacement from an earlier baseline does
not block acquisition. Angle diagnostics print both
° and rad; other outputs use their configured units.

All plant-specific controller-design classes live under `open_loop/classes`,
with `Aeropendulum` prefixes, following the DC motor velocity plant layout. There is no
plant controller package folder. Required MATLAB EOM, Simulink and Coder entry
functions remain at the plant root; shared infrastructure stays in
`+controller_design`. Reference-client scripts remain under `control/plants`.

After dynamics discovery, the workflow plans, captures, saves, validates and analyzes the equilibrium
experiment in the main script. `AeropendulumEquilibriumAcquisition.plan` owns the
staircase plan. `AeropendulumEquilibriumMap` has no acquisition or persistence wrapper.
Rejected-capture evidence is saved before the main script's acceptance checks.

DC motor velocity output validation, mapped sanity checks and aeropendulum equilibrium
experiments share `signals.StaircaseInput` for command expansion and hold bounds.
Its observed-hold helper recovers complete plateaus from echoed commands.
`PlateauAnalysis` supplies common median, robust sigma, mean, span and fitted-drift
statistics to DC motor velocity validation and equilibrium analysis. Experiment timing,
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

### Manual motor-off releases

Ringdown is the first stage of `run_aeropendulum_open_loop`, before any powered
experiment. All commands remain motor-off. There are no angle targets, angle-entry
dialogs or Stop and Save window. A live filtered-angle trace marks the detected
turning point; closing the plot does not stop acquisition. Instructions and phase
changes print to the MATLAB console. Each completed trial gets a final plot with
the turning point and fitting start, saved as a PNG beside its MAT file. Follow this sequence for each release:

1. Leave the pendulum hanging, hands off, for its stationary baseline.
2. Pull near horizontal and let go gently, without pushing. No stationary hold
   or release cue is required; the exact angle is measured.
3. Leave it untouched until capture completes.

The filtered primary measurement drives turning-point detection, guidance, logging
and quality checks; raw auxiliary channels are diagnostic only. The observed peak
is tracked sample-by-sample. An inward retreat of `inwardExcursionFraction` of that
peak (currently 0.10), with a filtered-noise/rest-tolerance floor, confirms departure.
The preceding measured maximum is saved as `ReleaseIndex`. Either side of hanging
is supported. No powered excursion ceiling is applied to these motor-off
captures. Resolved oscillations and return to hanging are checked before a trial
is accepted. Release technique is left to the operator; there are no shove or
contact-detection rejection rules.

`validation.ringdown.trialCount` defaults to three: two training releases and one
held-out release. `discoveryWindowSeconds` supplies an initial analysis-window
seed, with no hold requirement. The first decay has the configured
rest-wait budget as its timeout; its resolved peaks supply period and decay-rate
estimates for later timeout planning. Capture completes as soon as at least three
positive and two negative peaks are resolved and the filtered angle has returned
to stable hanging over the plant’s two-second `AeropendulumBaselineGuard`
observation window. Baseline acquisition checks the filtered P95–P5 span.
Ringdown additionally checks median distance from its own pre-release hanging
reference; both must fit the configured rest tolerance. The same test is used for completion and quality acceptance;
a brief hanging crossing cannot complete the capture. An expired timeout rejects
the capture instead of treating it as complete.
Later timeout planning conservatively allows a release up to half a rotation;
it does not require a particular starting angle. Powered dynamics are not needed.

Each trial saves configuration, plan, guidance seeds, full `rawRun` and quality
`result` in `aeropendulum_guided_ringdown_<session>_<trial>.mat`. Raw captures are
saved before quality checks. Each attempt must pass capture checks and mechanical
validation before the next trial begins. The first training release fits initial
mechanics; each subsequent training release refits jointly and must preserve the
acceptance of all earlier releases. The last held-out release is evaluated with
frozen training coefficients. A failed attempt is saved separately and the console
asks `r` to repeat the same trial or `q` to quit. Attempt numbers prevent overwriting
failed evidence; only accepted attempts enter `ringdownTrials` and the final model.
The main MAT file saves accepted paths, roles and mechanics without refitting them
at the end. Plot titles report the attempt's final validation outcome.

Training releases fit the sampled motor-off sine-gravity recurrence. Nonnegative
least squares seeds a joint free-decay simulation fit of damping/inertia and
gravity/inertia. `releaseExclusionCycleFraction` (currently 0.125) excludes the
immediate turning-point region. The fit also cannot start before confirmed inward
departure (`InwardIndex`), so a slow retreat or pause near the observed maximum
is excluded. `FitStartIndex` marks the first retained sample.
Only the first two retained measured samples initialize each simulation;
held-out releases never enter parameter optimization. Every training and held-out
release must meet `validation.ringdown.maximumNormalizedRmse` (currently 0.20):
simulation residual norm divided by the centered measured decay norm, excluding
the two retained initial samples. This configured requirement is not a confidence bound.

The main MAT file saves `mechanics`, including coefficients, per-trial errors,
predictions, split and acceptance, before rejecting failed validation. Accepted
values pass through `modelData.Mechanics` and are fixed in each powered NLARX
model, retained in `UserData.Mechanics` and included in checkpoint identity. These
are sampled filtered ratios, not separate inertia, mgl, friction or powered
aerodynamic damping estimates. Ringdowns are not merged into powered validation
or test records. Hanging rest is confirmed again before any powered command.

Simulation and code generation share `AeropendulumController.step` for reset,
controller-family dispatch, quantization and fault classification. The Simulink
S-function adapter only schedules that update, stores its state and logs the
returned diagnostics. The Coder entry function only exposes the same update and
sets generated C type names. Host parity replay calls the same class method.
Simulation update timings include quantization and fault handling. DC motor velocity uses
the native Simulink PID block and generates that block's implementation.

### Firmware diagnostics

The open-loop firmware prints event logs at **115200 baud**: boot reset reason
(including brownout, panic and watchdog indicators), initialization failures, run
start/completion, command underrun, result overflow and transport abort reasons.
Fault logs include run counters and the last applied command where available.
The actuator is stopped before fault logging; logs are outside critical sections
and are not emitted per sample. Upload the rebuilt firmware to enable the matching Wi-Fi log contract. MATLAB
connects automatically to `mcu.port + 1` (4211 with the current plant endpoint),
saves incoming messages to the printed `_firmware.log` path without echoing
firmware chatter to the console. Experiment instructions and phase changes remain
visible.
Returned captures expose `FirmwareLogPath`; the file survives acquisition errors.
Each completed result-batch write logs `result_batch` with MCU uptime at write
start/end, batch size and cumulative `submitted_samples`. Compare those sample
counts with the host timing CSV's `received_samples` to locate delivery stalls;
the two clocks have different origins. Submission means the firmware socket
accepted the bytes, not that MATLAB received them. These events are per batch,
including the final partial batch, rather than per sample.
Both fixed and interactive acquisitions use this connection. The binary sample
stream remains on `mcu.port`. A separate low-priority firmware task drains a bounded
32-event queue, so network log writes do not run in the acquisition task. Events
queued before a monitor connects are retained until read; excess events are dropped.
Each new log connection reports reset reason and uptime. Serial at 115200 baud
remains available for startup or network troubleshooting.
A sudden power loss may prevent the final fault line from being printed; a later
boot line provides the ESP32 reset reason, not an ESC-specific diagnosis.

Acquisition startup prepares command buffers and connects the log socket before
opening the acquisition socket. The firmware's five-second request-header timeout
therefore excludes log connection and buffer preparation time. Read failures log
the phase, received/expected bytes, connection state and idle duration; successful
headers log their protocol fields and requested sample count. An abort counter
line can still describe the preceding completed run when the new request failed
before the runner started; use the header and START lines to identify the run.

Open-loop firmware also checks the logged filtered sample locally at 200 Hz.
`controller.maximumAngleDegrees` lives in the firmware plant configuration and
is inherited by host configuration. Boot with the arm stationary at hanging rest:
the initial filtered angle establishes the firmware reference. During powered
acquisition, a nonfinite filtered angle or an excursion reaching that limit aborts
the runner, stops the ESC, and latches motor-off until reboot. Motor-off manual
ringdowns remain permitted. The firmware log records the violating filtered
angle and reference. Rebuild and upload firmware to enable this protection.
The limit remains 90°; cutting thrust at horizontal does not prevent momentum
from carrying the arm beyond horizontal.

The live equilibrium staircase now also closes acquisition immediately on a
nonfinite sample, controller angle violation, or expired settling budget. It
never waits for queued powered commands or a motor-off observation hold on these
fault paths. The 37° settled turnaround target remains separate.

The main open-loop dynamics steps use
`AeropendulumEquilibriumAcquisition.capture_sequence`. It checks every newly received
filtered sample against the session hanging reference and closes the acquisition
socket immediately on nonfinite output or the controller angle limit (currently 90°).
The 37° `maximumExcursionFromHangingDegrees` is a settled staircase turnaround
target; transient crossings do not reject finite step captures. Closing makes
firmware abort and stop the ESC; it does not wait for queued powered commands to
drain. Communication latency and momentum still permit overshoot, so this is not
a guaranteed mechanical angle bound. Rejected captures are saved before raising
an error; the dynamics evidence is `stepAttempts` in the main MAT file. Fit
acceptance limits are unchanged. The smaller equilibrium target is a cautious
excitation choice, not proof of safe transient behavior.

Interactive captures intentionally close their acquisition socket once their
completion condition is met. Firmware records motor-off ABORT and TCP-client
disconnect messages for that closure; these alone do not indicate a failed
experiment. Their expected sample count is the maximum interactive budget, not a
required capture length. Full diagnostic messages remain in the saved firmware
log; host acquisition failures still raise their normal errors.

The BMI160 gyro uses a ±1000°/s range for near-horizontal motor-off releases.
The counts-to-rate conversion is derived from the same range constant, including
the stationary bias-calibration threshold. Firmware built with the previous
±250°/s range may clip during large swings; existing fused-angle captures cannot
establish whether clipping occurred because raw gyro counts were not logged.
Upload the rebuilt firmware before acquiring fresh ringdowns. Changing the range
does not retroactively repair recorded angles or validate the mechanical model.

The protected dynamics step starts `safeStep.thrustDeadzoneStartMarginUs` (20 us)
above the thrust map's deadband upper command, then advances by the normal
plant command increment.
`SystemDynamics:StepResponseTooSmall` and `AeropendulumDynamics:PoorFit` advance
to the next command within configured ESC bounds. Each attempt starts from
confirmed hanging rest and uses live filtered-angle protection. Protection,
transport, invalid measurements and other failures stop without increasing the
command. The retry ends when a fit succeeds or the configured upper command fails.
`stepAttempts` retains each plan, raw capture, baseline, protection status, dataset
and failure; `stepCommandUs` and `stepDataset` identify the accepted attempt.

Validated ringdown results are saved separately in `data/aeropendulum_ringdown_results.mat`
before powered acquisition starts. The main workflow automatically reuses this file
when the filtered measurement contract, sample rate, motor-off command, ringdown
settings, analysis source and BMI160 source match. Changes to powered step targets
or the powered excursion ceiling do not require new ringdowns. Delete this file
when the physical pendulum or flashed sensor firmware changes to force fresh releases;
the source comparison cannot identify what firmware is actually flashed.

Powered-step acceptance uses `validation.stepResponse`: post-step data and the first fitted
natural period must each have R-squared >= 0.98 and response-normalized RMSE <=
0.05. These are explicit engineering acceptance limits, not physical constants.
Pre-step baseline samples do not improve these scores. Existing signal, sampling,
window and covariance checks remain required. Responses below noise and powered-step
quality rejections advance to the next bounded command from hanging rest. Passing fits resume the normal
pipeline without a separate review stop. Model confidence intervals remain
conditional on the assumed powered-step structure.

During incremental powered-step discovery, quiet captures reuse the hanging reference
without another baseline capture or rest-check message. Every two-second block
must pass the same filtered P95–P5 span and median-offset criteria as the baseline
guard, using the configured hanging-rest tolerance. This avoids treating normal
sensor variation as movement merely because the initial noise estimate was tiny.
Movement requires the normal motor-off rest check before retrying; acquisition
and protection failures remain fatal.

Incremental powered-step commands with no filtered movement use the existing equilibrium
discovery hold (currently 0.4 s after the echoed powered step, plus the shared
pre-step baseline). Movement detection uses that capture's filtered pre-step
noise. Quiet partial captures are saved and skip powered-step fitting; moving captures
retain the full step duration and angle protection. These short probes establish
only that no response was detected during the discovery hold, not zero delayed
response at that command.

Dynamics discovery has no minimum angle target. Moving captures proceed directly
to powered-step fitting, which retains response-to-noise and fit-quality checks alongside
live angle protection.

Equilibrium mapping starts at the accepted dynamics-step command. It retains
motor-off baseline/return holds and does not replay commands below that floor.

The final motor-off mapping hold extends until filtered window medians return to
hanging rest and window spans/drifts meet the configured rest tolerance. Fitted
powered settling time is a minimum hold, not evidence of motor-off settling.
Failure to return within the existing rest-wait sample budget rejects the capture
with the return-to-rest reason retained in acquisition status.

### Powered-step shape acceptance

Accepted powered-step fits retain `ShapeDiagnostics` and print a measured/fitted feature
comparison. Response direction is normalized by the measured steady displacement.
The first significant overshoot, opposite-side rebound, and second overshoot
provide amplitudes, times after the applied step, measured period, and same-side
decay ratio. Extrema come from each response independently, not the fitted period.

Prominence and displacement from equilibrium must exceed
`validation.stepResponse.featureNoiseSigmaMultiplier` times the larger robust baseline
or final-tail scatter, with a numerical floor. This is a noise heuristic, not a
confidence interval; unsettled tails can inflate it and powered transient noise
may differ from tail noise. Missing features are reported as NaN; three-extrema
resolution is reported separately for measurement and fit. These features do not establish tail stationarity. Three resolved alternating
extrema and decaying same-side amplitudes are required in measurement and fit.
Amplitude errors must be within 5% of measured step displacement, extrema timing
within 10% of measured period (with a one-sample floor), period within 10%, and
absolute decay-ratio error within 0.15. These are explicit engineering tolerances
in `validation.stepResponse`, not confidence bounds. Unresolved measured shape raises
`SystemDynamics:UnresolvedStepShape`; missing or mismatched fitted features raise
`SystemDynamics:StepShapeMismatch`. Both advance discovery to the next configured command increment after the
hanging-rest check, until a fit passes or the actuator upper bound is exhausted.
Protection and transport faults still stop acquisition. The attempt and raw
capture remain saved. Existing R-squared and normalized-RMSE
acceptance criteria also remain active.

The thrust calibration consumed by nonlinear identification is voltage-aware: command PCHIP curves at measured calibration voltages, with interpolation inside measured command/voltage support. The thrust-stand workflow qualifies 8–12 V by default and requires independent manual checks at held-out commands and voltages. Every powered NLARX regressor uses both the measured command and voltage with its identified path delay. Additional fitted voltage corrections are compared inside the same nonlinear family. Old command-only calibration artifacts must be replaced and the model refitted; a passed static map alone does not verify dynamic battery-sag robustness.

Identification requires a saved, passed validation verdict whose full resolved
configuration matches the active configuration. Missing, failed or incompatible
evidence stops identification before hardware acquisition and leaves existing
identification evidence untouched. Rerun validation after configuration changes.

Identification now enters the same `run_identification` lifecycle as both DC motor
plants. `AeropendulumIdentificationWorkflow` supplies the existing ringdowns,
protected steps, equilibrium map, coordinate preparation, nonlinear candidates,
checkpointed delay search and independent test gate. The entry script no longer
owns orchestration. The runner records stage failures and retains completed
standard and interactive captures in the primary identification artifact.

Control is not implemented by this workflow: successful identification reports
`IdentificationPassed=true`, `Status="IdentificationComplete"`,
`ControlStatus="NotImplemented"`, `ControllerIsDeploymentReady=false` and
`Passed=false`. These values do not describe a deployment-ready controller.

Validation also enters the shared `run_plant_validation` lifecycle through
`AeropendulumValidationWorkflow`. Protected dynamics precede powered output sanity;
this physical ordering differs from channel-wise motor validation. Existing
sampling, adaptive/dynamic noise, filter and fresh repeatability gates remain.
Output coverage reuses the sanity staircase's measured equilibrium map. A generated
filter returns `Status="RequiresFirmwareValidation"` and `Passed=false`; later
phases and identification cannot proceed until fresh deployed-filter validation.
