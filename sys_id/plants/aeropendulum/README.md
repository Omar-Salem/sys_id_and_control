# Aeropendulum system identification

From the repository root in MATLAB, run `setup_sys_id_paths`, then
`validate_aeropendulum` or `run_aeropendulum_open_loop`.
Control System Toolbox, System Identification Toolbox and Signal Processing
Toolbox are required.
Use the aeropendulum open-loop firmware and a static thrust map from
`sys_id/plants/thrust_stand/thrust_stand_static_map_*.mat`.
The newest map is loaded; supply, motor, propeller and rig must match its calibration.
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
`AeropendulumRestGuard` acquires ordinary two-second motor-off blocks and uses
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

1. Output sanity: a fixed ascending staircase up to the calculated energy-bounded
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
   `AeropendulumDynamicNoiseAcquisition`: five bounded two-tone captures by default,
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
`measurement_filtering.MeasurementFilterDesignPolicy`. `AeropendulumFilterDesignPolicy` selects the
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

Before acquisition, `aeropendulumValidation.HorizontalHover` assesses horizontal
torque balance from `thrust * motorArm = mass * g * COMArm`. It compares nominal
and conservative capacity using the configured COM and thrust-map uncertainties,
within the configured actuator limits and measured map domain. It does not apply
the bounded-step backoff or extrapolate the map. This replaces an output-range
experiment with a calculation: static torque capacity does not establish dynamic
arrival, controlled hover stability or continuous motor capability. The map must
match the supply voltage, motor and propeller. No horizontal-hover run is acquired.

The complete input vector is built before acquisition, using the same normal
acquisition path as the DC motor. It starts with a 1-second motor-off baseline,
increases by 1% full scale (10 us), includes the exact calculated final command,
then returns to motor-off for 1 second. Each powered plateau lasts 0.4 seconds.
There are no intermediate motor-off resets or live command decisions.

Output sanity checks for movement in the expected direction. Reaching or exceeding
the configured excursion angle is accepted; the staircase ends at its calculated
command ceiling. Timing defaults live in
`AeropendulumStaircaseAcquisition`, as experiment defaults do in the DC motor
classes. `validation.movementDiscovery`
contains the movement/noise and resting-stability thresholds.

Results are exposed as `outputSanity`, `systemDynamics` and
`aeropendulumValidation`, including `aeropendulumValidation.SampleRateAudit`
and `aeropendulumValidation.NoiseProfile`. The latter includes `Off`, `Free`,
`FreeCapture` (raw data and analysis indices), a summary table and the
shared `Metrics`, `Checks` and `SignalIsClean` results.
`aeropendulumValidation.Repeatability` contains the shared repeatability result.
Validation does not identify deadzone or ringdown parameters or measure output range.

## Open-loop identification

The script follows the DC motor stage order:

1. Plant dynamics: acquire the bounded powered step and fit a delayed,
   underdamped SOPDT model to the filtered output. Its bandwidth drives richness
   checks and its decay-envelope time constant supplies experiment timing. The
   fitted natural frequency and damping ratio seed the nonlinear model's free
   parameters; they are initial guesses, not passive-physics calibration.
   There is no ringdown acquisition or ringdown-artifact dependency in this workflow.
2. Breakaway: the fixed staircase confirms motion in two measurement windows
   at the same command after capture. A compatible `data/aeropendulum_deadzone.mat` checkpoint
   can restart at the last nonmoving command. It measures pendulum movement onset,
   not unloaded motor spin-up or a hold/release threshold.
3. Datasets: reuse `IdentificationDataAcquirer`, as the DC motor does: five
   multi-level APRBS training runs, five swept-chirp validation runs, and five
   slew-limited extrapolation runs used as the independent test set. Frequency,
   duration, APRBS clock and transition timing come from the powered-step fit.
   `AeropendulumIdentificationPolicy` supplies the operating bounds; both those
   bounds and the extrapolation bounds stay below the selected command ceiling.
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
   nonlinear candidate complexity over the captured range. The step energy bound
   does not establish an envelope for repeated APRBS or chirp excitation.
5. Models: initialize and fit the nonlinear EOM, sigmoid-network NLARX and
   Hammerstein-Wiener candidates. Training fits parameters; every accepted model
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
   A separate physics-informed NLARX family estimates linear coefficients on
   filtered-angle lags, `sin(y(k-1))`, and delayed normalized command and its square.
   It uses `idLinear` on these nonlinear regressors, retaining sigmoid NLARX as a
   separate baseline. Command normalization uses the same motor-off reference and
   command span as the EOM. No fixed deadband is assumed. Its candidates use the
   same discovered orders, delay grid, simulation-focused fitting and validation
   selection as the other families.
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
   is installed and licensed (`useParallel` defaults to true). Pool startup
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

For offline model-search iteration, run `run_fit_aeropendulum_models` after
`setup_sys_id_paths`. This temporary fitting-only script loads the preserved
`data/aeropendulum_fitting_datasets.mat` snapshot (training, validation, test,
acquisition configuration, fitted dynamics and richness results). It never
acquires data or connects to firmware. Model-selection settings are read from the
current `config.json`; acquisition metadata remains from the snapshot. Results
are written separately to `data/aeropendulum_model_fitting.mat`. The full pipeline
and offline script share `AeropendulumModelFitting`; the current search strategy
is unchanged. The offline script does not run the subsequent uncertainty stage.

Fixed artifacts in `data/` are `aeropendulum_open_loop.mat`,
and `aeropendulum_deadzone.mat`. They include settings,
raw data and analysis. Model outputs follow the DC motor names: `modelFit`,
`candidateRows`, `bestCandidate`, `best_model` and `worst_case_relative_model_error`.
Compare/residual plots support review; model ranking is not automatic acceptance.
Controller tuning and firmware code generation are not part of this script.

## Physics and model assumptions

Step selection bounds motor work against restoring potential:

`(1 + thrustError) * max(abs(thrust(u) - thrust(off))) * motorArm * thetaLimit`
`<= (1 - energyReserveFraction) * mass * g`
`* ((1 - centerOfMassArmRelativeUncertainty) * estimatedCOMArm) * (1 - cos(thetaLimit))`.

The `safeStep` settings `centerOfMassArmRelativeUncertainty`,
`energyReserveFraction` and `commandBackoffFraction` control the margins as
fractions between 0 (inclusive) and 1 (exclusive).
Selection uses the shortest COM arm, reserves the configured
fraction of restoring energy, assumes no damping and backs off the command
increment above motor-off by the configured fraction.
`safeStep.thrustMapRelativeUncertainty` defaults to a 20% upper thrust allowance;
it must cover calibration error and transient overshoot. The fixed staircase
uses this calculated command ceiling and records measured excursions without
failing on an angle-limit crossing. The work-energy calculation depends on
the stated model and map assumptions and is not a certified physical angle limit.

The grey-box EOM uses angle, angular rate and actuator-induced acceleration:

```
v = max(0, (command - motorOff)/commandSpan - deadband)
targetAcceleration = linearCommandGain*v + quadraticCommandGain*v^2
angleAcceleration = -gravityGain*sin(angle) - damping*angularRate + actuatorState
actuatorStateRate = (targetAcceleration - actuatorState)/tau
```

The thrust map bounds experiments; it is not used as the fitted actuator law.
Ringdown seeds gravity and damping and sets the identification timing from its
measured amplitude-decay envelope. All models use angle relative to the
capture's pre-pulse median and command above motor-off, with zero initial states.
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

`run_aeropendulum_movement_sanity` verifies initial hanging rest, then opens the
existing ESC slider and angle plot using that fixed baseline.
It uses the configured actuator range rather than the thrust-map step ceiling.
MOTOR OFF resets the command; STOP AND SAVE or closing the window records a
motor-off tail. The host checks the excursion limit and a 60-second session cap.
Its queued commands and network delay make this a diagnostic, not an emergency stop.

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
