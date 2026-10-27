# DC motor / aeropendulum alignment audit

Date: 2026-10-27. Source baseline: `3ecebde`.

This is a source audit of the active open-loop scripts, their acquisition and
validation dependencies, model fitting and uncertainty estimators, plant JSON
configuration, sensor implementation, filter generation, and open-/closed-loop
firmware consumers. It is not a certification of hardware behavior or complete
repository equivalence. No hardware acquisition or deployment was performed.

## Confirmed unresolved issues

### 1. Sensor cadence is not the logging cadence — high priority

`firmware/sensors/bmi160_angle_sensor/src/Bmi160AngleSensor.cpp` sets both IMU
rates to 100 Hz. `firmware/plants/aeropendulum/config.json` sets the MCU loop to
300 Hz. The angle calculation reads accelerometer values only; setting the gyro
rate does not change that calculation.

`SampleRateAudit.calculate_metrics` uses configured sample time, fitted tau,
bandwidth and model rise time. It does not establish sensor update cadence.
`acquisition.RunValidator` checks logging timestamps, which also do not establish
measurement freshness. DC motor estimates velocity from encoder observations on
its loop; this is a real acquisition difference, not evidence of an equivalent
300 Hz independent IMU measurement stream.

Consequence: a passing audit can overstate effective measurement resolution on
the pendulum. Raising the logger rate alone cannot establish a higher sensor ODR.
Resolve the sensor/loop configuration deliberately and report logging cadence
separately from verified sensor cadence; repeated values alone cannot prove ODR.
Do not relax fit thresholds to conceal this distinction.

### 2. Generated-filter interface — resolved after this audit

`MeasurementFilterCodeWriter` generates `reset(float initialValue)`.
Aeropendulum calls that signature. DC motor open-loop `ExperimentRunner` and
closed-loop `VelocityController` call `reset()` with no arguments.

Both wrappers alias `GeneratedMeasurementFilter` when its header exists. With no
generated header the DC bypass wrapper compiles, masking the incompatibility.
A compile-only probe using a header emitted by the current writer and the DC
wrapper failed with “too few arguments” at `filter.reset()`.

Resolution: DC open-loop and closed-loop consumers now call `reset(0.0f)`;
the bypass wrapper accepts the same `reset(float)` interface as the generator.
Aeropendulum continues to initialize from measured pitch. DC now also checks
`SampleRateHz` against its configured loop rate at compile time.

Verification: all 10 parameterized filter tests passed across both plant
wrappers, including causal numerical replay, pass-through and sample-rate
mismatch rejection. DC open-loop (hybrid) and closed-loop firmware builds passed.
No firmware was flashed. The incompatibility above describes the audit baseline,
not the current fixed code.

### 3. Common-library location is still hardcoded in aeropendulum

DC motor declares `commonMCULibrary.path` in its sys-ID JSON and
`config.ProjectConfig` resolves it relative to that JSON. Aeropendulum lacks the
entry and reconstructs its filter destination from parent directories inside
`run_validate_aeropendulum.m`.

The recent move fixed the destination folder, but not this configuration-pattern
difference. Add the existing configuration contract and consume the resolved
path rather than maintaining another path-building convention.

### 4. Repeatability excitation — resolved after this audit

Both plant policies now call `RepeatabilityPolicy.bounded_two_tone_input`, using
the same bandwidth-scaled frequencies and waveform. Aeropendulum spans motor-off
to its selected step-command ceiling; DC spans its configured actuator limits.
The shared five-run analysis, motor-off reset and hanging-rest acquisition guard
remain in place. The ceiling is a command bound, not a new proof of an invariant
angle envelope under time-varying excitation.

Regression coverage compares the pendulum waveform directly with the DC policy
under the same command bounds, checks nonconstant excitation and endpoint bounds,
and retains filtered-output, excessive-scatter and hanging-rest checks.

### 5. Output-range validation is missing as an explicit stage

`run_motor_validation` ends with shared `OutputRangeAnalysis`.
`run_validate_aeropendulum` marks validation passed after repeatability and has no
`OutputRange` result. Its initial bounded staircase observes movement and
direction, but does not produce the DC output-range contract.

Do not copy DC's full actuator sweep into a free pendulum. Either supply a bounded
plant policy for the shared stage or explicitly define the validated bounded
range and document why it replaces that stage. Presently the omission is not an
implemented equivalent.

### 6. Nonlinear candidate screening lacks an equivalent physical-validity gate

`LinearModelSelector.screen_candidates` screens stability, same-sample
feedthrough and worst-run validation performance. `NonlinearModelComparison`
screens finite evaluation, free-parameter count and worst-run validation fit;
it does not provide corresponding explicit stability/feedthrough status.

An LTI `isstable(ss(model))` call cannot simply be copied to nonlinear models.
Nevertheless, finite performance on the measured validation records does not
establish physically acceptable behavior over the declared operating envelope.
Define family-appropriate causality and bounded-rollout/equilibrium checks, with
unsupported checks recorded explicitly. This remains unresolved, particularly
before any future controller work.

### 7. Fit-search and ranking policies are only partly shared

Both selectors use shared validation metrics, repeatability-derived practical
equivalence, and one finalist per family. However:

- DC polynomial orders remain 1–6; richness candidate orders drive its state-space
  orders. Aeropendulum uses richness candidate orders for NLARX/NLHW.
- DC calls `InputDelaySearch.candidates(0, 1)` and therefore searches 1–6 samples.
  Aeropendulum also adds neighbors around the fitted step delay at the actual
  sample time. Its grey-box EOM has actuator lag and no explicit transport delay.
- DC ranks equivalent fits by state order before free parameters, and additionally
  records cancellation/fragility diagnostics and a within-family BIC tie-breaker.
  Nonlinear ranking uses free parameters without those linear diagnostics.

Some distinctions are appropriate to model families; the search ranges are still
policy differences, not full alignment. Keep common ranking principles explicit,
with family-specific complexity/validity adapters instead of assuming matching
class names imply matching behavior.

### 8. Validation orchestration and failure artifacts differ

DC validation is a callable function with injected acquisition, structured
`Failure` details and a `ThrowOnFailure` option. Aeropendulum validation is a
script with embedded acquisition, prompts, filter generation and reporting. Its
catch block preserves workspace values and rethrows, without the same structured
failure result or guaranteed disk checkpoint of every completed validation stage.

Aeropendulum identification does checkpoint captures, so this is also inconsistent
within the plant. Move workflow behavior behind a callable plant orchestrator and
keep the script thin; preserve manual clamp prompts as explicit plant behavior.

## Other differences that must remain visible

| Area | Current difference | Assessment |
| --- | --- | --- |
| Step model | DC FOPDT, pendulum underdamped SOPDT | Intentional plant dynamics; shared planner/acquisition/analysis already reused. |
| Excitation bounds | DC configured limits; pendulum lower work-energy ceiling | Intentional. Pendulum operating bounds use the same 25–85% pattern inside that ceiling. |
| Initial conditions | Pendulum waits for filtered hanging rest and centers filtered angle/command; DC does not use that coordinate transform | Intentional. Rest checks occur before whole runs, not isolated pulse segments. |
| Breakaway | DC shared directional breakaway/hold workflow; pendulum fixed ascending staircase and custom cache | Partly justified by actuator/plant differences; implementation and result contracts are not shared. |
| Noise/filter design | DC shared policy-based multi-level noise analysis stops on failure; pendulum custom free-step/optional clamped analysis can design a replacement filter | Mechanical test differences are justified; reusable analysis/orchestration is still asymmetric. |
| Filter deployment | Pendulum generates a replacement and asks for firmware deployment/revalidation; DC validation has no equivalent active generation stage | Workflow gap, not a completed repo-wide filter-design pipeline. Root `filtering.m` is an offline exploratory script. |
| Uncertainty | DC LTI frequency-response family spread; pendulum validation-trajectory spectral residuals plus family spread | Intentional mathematical distinction. Neither is a certified global robust bound. |
| Artifacts | DC caches dynamics under shared resources; pendulum checkpoints a broader run artifact under plant data | Operational convention differs; not inherently incorrect. |
| Controller | DC tuning/readiness/codegen and closed-loop firmware exist; pendulum has neither | Intentional current scope. Future firmware must consume the plant common filter. |
| Passive ringdown | Standalone pendulum classes and config remain, but active identification does not call them | Inactive legacy surface; no ringdown dependency in the main workflow. |
| Protection | Pendulum horizon actuator remains active on this branch | Plant-specific and uses the same filtered sample as logging. Historical removal requests on other branches do not establish its removal here. |

## Verified common behavior

- Both active identification workflows use `IdentificationDataAcquirer`: five
  training APRBS records, five repeated validation chirps, and five slew-limited
  extrapolation records, with timing derived from fitted dynamics.
- Both use `DataRichnessAnalysis` and its `require_usable` decision.
- Both output contracts put the filtered operational signal first and mark the
  raw auxiliary channel diagnostic. Shared identification excludes diagnostics.
- Aeropendulum logging and horizon protection consume the same filtered sample;
  DC closed-loop feedback consumes the same plant common filter as open loop.
- The common-library filter location is now aligned; a remaining stale test
  fixture reference from that move was corrected during this audit.

## Verification and limits

The acquisition, richness and nonlinear-selection suites passed (13 tests).
The filter-writer suite initially failed all five tests because its fixture still
copied the former aeropendulum open-loop wrapper location. That reference was
corrected and all five tests passed on rerun: 18 targeted offline tests passed
in total. `git diff --check` also passed.
The DC generated-filter compatibility compile probe failed as described above.
No behavioral fixes were applied in the initial audit. The subsequent filter
compatibility fix and its verification are recorded under finding 2.

Recommended order: establish trustworthy measurement cadence; unify the generated
filter interface and configured destination; settle bounded repeatability/range
coverage; then align orchestration and model-family screening/search contracts.
A subsequent source audit plus offline regression checks and hardware validation
is needed before claiming those findings resolved.
