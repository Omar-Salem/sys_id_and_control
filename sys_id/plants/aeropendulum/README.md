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
Clamped holds use their own reference, and motor-off ringdown starts immediately
after the powered step to observe the decay.

## Validation

`validate_aeropendulum` runs five stages, with conditional FilterDesign between
NoiseProfile and Repeatability:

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
   Otherwise acquire one additional fixed step at the same bounded command,
   with fitted settling time plus a bandwidth-derived analysis window for both
   the motor-off baseline and powered hold. Initial motor-off settling, powered
   transients and the final motor-off tail are excluded from noise analysis.
   Completed acquisitions stop the motor. The optional clamped vibration
   measurement is currently disabled by
   `validation.noiseProfile.clampedMeasurementEnabled = false`; validation
   proceeds using motor-off and bounded free-step measurements, with no
   clamp/unclamp prompts. Set it to `true` to restore the prompt and a fixed
   sequence of clamped command holds, including the configured upper limit,
   followed by motor-off. This full-range sequence is acquired only when clamped.
   Hold duration includes the fitted settling time and an analysis window with
   three frequency bins across the plant bandwidth's upper confidence boundary.
   Total RMS, in-band RMS, PSD and mean pitch are reported separately for the
   free-rig data and clamped holds. Clamped mean shifts use the new clamped
   motor-off hold as their reference. Each window retains its own spectral
   resolution; unresolved bands and an unavailable free settled window are
   reported. The shared DC motor cleanliness gate checks the free-step response
   span, finite output, P95 RMS noise (5% of span) and powered-window in-band
   RMS noise (1% of span). Limits are under `validation.noiseProfile`. A missing
   settled free window or unresolved powered spectrum fails the gate. The short
   off spectrum retains its diagnostic resolution status. Clamped measurements
   remain diagnostics because clamping suppresses the true response span.
   `ClampedMeasured` records whether these measurements were acquired; skipped
   clamped data and results remain empty.
   Both plants use the same noise plot: native-bin residual amplitude spectra
   with fitted-bandwidth and confidence shading, followed by a concatenated
   steady-window residual spectrogram. Optional clamped RMS and pitch-shift
   diagnostics appear in a separate figure.
   Raw captures and results are retained before the gate can stop validation.
5. Repeatability: after the noise gate passes, the script prompts you to unclamp
   only if a clamped measurement was acquired. The shared DC motor `RepeatabilityAnalysis`
   acquires five identical 5-second two-tone profiles between motor-off and the
   selected step-command ceiling, using the same bandwidth-scaled waveform as DC motor,
   with motor-off resets and cooldowns based on fitted settling time. The same
   response-normalized scatter metrics and 5% failure threshold apply. The
   shared rest check runs before every run, extending motor-off observation
   in two-second blocks until the original hanging baseline is recovered.
   Repeatability captures are retained even if its gate fails.

When the signal is not clean, FilterDesign reuses the captured raw-pitch diagnostic
to design a replacement SOS filter. No additional experiment is acquired.
It replays each complete step and clamped capture causally, with single-precision
coefficients and the same constant-input initialization as firmware. Existing
noise calculations check the free response; each acquired clamped command must also meet
the total and in-band noise limits relative to the free response span. Motor-off
and motor-on results remain separate. Mean pitch shifts remain diagnostics;
reduced RMS does not demonstrate correction of bias or aliased vibration.
With clamped measurements disabled, filter design uses the recorded free-step
data and reports that limited command range as its evidence; full-range
vibration rejection remains unmeasured.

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
They apply to the established steady sequence and every measured clamped hold;
they are not a confidence bound or proof across independent captures. `Candidates` records predicted ratios, headroom, and acceptance for the
full search; the selected design reports its worst-case ratios and reserve.
Validation prints all candidate orders/cutoffs, stability/DC-gain checks,
gain/phase margins, replay status, worst noise ratios, separate total/in-band
headroom, reserve margin in percentage points and failed conditions. Negative
headroom exceeds the validation limit; a negative reserve margin misses the
additional design reserve. Skipped replay checks and unmeasured clamped holds
are explicitly distinguished from measured failures.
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
fresh measurements before Repeatability. The stage does not flash firmware.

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
`FreeCapture` (raw data and analysis indices), `Clamped`, a summary table,
the applied profile, the clamped raw capture and the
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
   NLARX and Hammerstein-Wiener search delays 1–6 samples plus the measured step
   delay rounded to samples and its immediate neighbors. The nonlinear EOM
   models actuator lag but has no explicit transport-delay element; its model
   notes record this limitation. EOM parameters remain free initial guesses.
6. Uncertainty: compare the best candidate from each family on the same validation
   inputs. `modelUncertainty` reports model-family spread and measured residuals
   over sufficiently excited spectral bins, with per-experiment input/angle ranges.
   Unsupported bins remain NaN. These are empirical discrepancies, not global
   nonlinear frequency responses or certified uncertainty bounds.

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
If no sequence stabilizes, validation stops before filter design. Filter replay
locks the captured operational output's selected indices; each candidate must
remain stable on that same interval and cannot shorten it to improve its score.
