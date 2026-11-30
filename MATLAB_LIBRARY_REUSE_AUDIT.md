# MATLAB library reuse audit

Date: 19 November 2026

## Scope and method

Repository-wide static audit of the 177 MATLAB files returned by `rg --files -g '*.m'`, including shared identification, validation, filtering, controller design, plant workflows and tests. Reviewed numerical implementation candidates against their callers and MATLAB R2026b documentation. This is a library-reuse audit, not a complete correctness review or a hardware validation. The excitation issue, five initial findings and four second-pass findings have been addressed. The reviewed-and-retained section records intentional project behavior.

## Fixed: persistent excitation

`sys_id/open_loop/identification/IdentificationDataAcquirer.m` and `DataRichnessAnalysis.m` now share `DataRichnessAnalysis.input_excitation`, which calls native `pexcit` on mean-centered `iddata`. Multi-experiment records remain separate. The requested order and MATLAB's actual maximum tested order are reported, so an order capped by insufficient record length cannot pass.

Removed the custom SISO Hankel-rank/normal-matrix excitation checks and the acquisition-only rank helper. The existing requested-order policies are retained: acquisition uses the measured time constant/sample time; dataset assessment uses twice the largest candidate linear order. These are project policies, not proof of nonlinear identifiability.

For multiple inputs only, the stacked input Hankel rank/conditioning check remains: MATLAB explicitly states in its installed `+idpack/+iodata/pexcit.m` documentation that individual-input excitation is tested and joint excitation is not. An identical pair of random inputs passes individually and fails jointly in regression tests. Joint conditioning now uses `cond(H)` directly rather than `cond(H*H')`; the old acceptance thresholds are converted by square root. SISO reports this check as not applicable. Frequency coverage remains independent.

Native reference: [pexcit](https://www.mathworks.com/help/ident/ref/pexcit.html).

## Resolved findings

### 1. Native FOPDT process-model estimation

`sys_id/open_loop/system_dynamics/FopdtStepResponseFitter.m` now estimates `idproc('P1D')` with `procest`, explicit zero-order-hold inputs, simulation focus, zero initial conditions and baseline-subtracted, normalized output. Physical gain and covariance are restored together using the same native factor transformation pattern already used by the SOPDT fitter.

Removed the custom `lsqcurvefit` model, initial parameter mapping, delay-dependent time-constant transformation, response equation and superseded helpers. The fitted `Model` contract is now `idproc`, consistent with SOPDT; its consumer test was updated. Existing filtered-primary-channel, baseline/noise, sampling-resolution, minimum time-constant coverage and fit-quality checks remain. Observation-window coverage is checked against the native fit instead of forcing the time constant into the admissible window.

Reference: [procest](https://www.mathworks.com/help/ident/ref/procest.html).

### 2. Native FOPDT covariance and parameter errors

Removed `pinv(J'*J)`, manual residual-variance covariance, the finite-difference time-constant gradient and hard-coded normal quantile. The fitter now uses `getcov(model,'factors')`, `setcov` and `getpvec` standard errors, with `norminv` for the requested local asymptotic interval.

Rank-deficient/nonfinite covariance, fits at the delay observation-window bound, and time-constant intervals containing zero are rejected. Native fits with exactly zero delay are refitted with that delay fixed, following the existing SOPDT pattern. Their uncertainty is explicitly conditional on zero delay; delay interval endpoints are restricted to nonnegative values. These are local asymptotic intervals, not certified global or boundary-aware coverage. This interpretation is retained in the result.

References: [getpvec](https://www.mathworks.com/help/ident/ref/idmodel.getpvec.html), [procestOptions](https://www.mathworks.com/help/ident/ref/procestoptions.html).

### 3. Native ordinary linear regression

`OutputSanityAnalysis.calculate_line_fit` now uses `polyfit(x,y,1)` and `polyval`. Finite-data selection and the existing undefined cases for constant inputs/outputs remain. The project-specific R-squared policy is unchanged.

Reference: [polyfit](https://www.mathworks.com/help/matlab/ref/polyfit.html).

### 4. Native median absolute deviation

Replaced explicit `median(abs(x-median(x)))` calculations with `mad(x,1)` in:
- `OutputRangeAnalysis.calculate_minimum_detectable_output_change`.
- `acquisition.RunValidator.calculate_robust_signal_spread`.
- `DeadzoneAnalysis.calculate_movement_threshold`.
- `FopdtStepResponseFitter.robust_sigma`.

Preserved vector orientation, Gaussian-equivalent scaling and existing zero-spread policies. No new helper class or toolbox abstraction was added.

Reference: [mad](https://www.mathworks.com/help/stats/mad.html).

### 5. Native balanced model-order reduction

`DataRichnessAnalysis` now processes `reducespec(ss(model),"balanced")` and obtains the diagnostic reduced model with `getrom(...,MaxLoss=0.05)`. This reuses the prior 95% state-energy policy without the custom HSV elbow/gap or cumulative-sum logic. The original model, native reduction specification and reduced model are retained; MATLAB `view` supplies the reduction plot. Obsolete gap and cumulative-energy result fields were removed.

The candidate range remains 1 through the full N4SID model order. The reduced order is a linear-model approximation diagnostic, not a certified physical or nonlinear order, and does not replace held-out candidate validation. Excitation requirements cover the full candidate range.

References: [reducespec](https://www.mathworks.com/help/control/ref/dynamicsystem.reducespec.html), [getrom](https://www.mathworks.com/help/control/ref/mor.balancedtruncation.getrom.html).

## Reviewed and retained

- Residual correlations: `ModelFitMetrics` already calls `resid` and `corrcoef`. Its lag loops compute Pearson correlation on each overlapping segment. `xcorr(...,'coeff')` and `resid` correlation output have different normalization/lag semantics; substitution would change the contract.
- Multi-input Hankel construction uses native `hankel` and keeps experiment boundaries. It remains necessary for the joint-input check omitted by `pexcit`.
- Frequency-coverage integration and noise-band integration use `periodogram`, `trapz` and explicit band-boundary interpolation. They implement project band policies; `bandpower` is not an automatically equivalent substitution.
- Filter design uses `butter`, `fir1`, `findpeaks`, `zp2sos` and `freqz`. Section-wise frequency-response products could be consolidated, but native `freqz(sos,...)` interprets a single-row SOS as a numerator vector. Do not blindly replace the loops. Filter replay uses native `filter` with per-section initialization required to reproduce firmware behavior.
- SOPDT estimation already uses `procest`; its peak-selection logic uses `findpeaks`. Its custom alternating-extrema and window checks enforce experiment requirements rather than replace the estimator.
- Linear identification and validation already use `n4sid`, `ssest`, `tfest`, `compare`, `resid` and native information criteria. Delay search seeds already use `delayest`.
- Controller tuning/robustness already use `pidtune`, `loopsens`, `margin`, `allmargin`, `diskmargin` and native model responses. Scenario aggregation, actuator limits and deployment policies remain project responsibilities.
- APRBS amplitude generation, actuator quantization, five-run aggregation, physical-model equations and reference-governor rules are application behavior. A binary `idinput` sequence or generic controller object is not an equivalent replacement.
- Scalar RMS/R-squared arithmetic alone is not grounds for a broad rewrite. Prefer meaningful deletion of numerical machinery over changing every short formula to a function call.

Reference for the SOS limitation: [freqz](https://www.mathworks.com/help/signal/ref/freqz.html).

## Verification

The excitation replacement passed 30 distinct targeted tests, covering constants, single tones, independent and duplicate MIMO inputs, experiment boundaries, insufficient testable order, generated quantized commands and dataset-richness integration.

Native FOPDT regressions cover positive/negative gain, zero/nonzero delay, baseline offsets, measurement/command-unit scaling of both estimates and covariance, primary filtered-channel selection despite an unrelated diagnostic channel, unresolved steps and insufficient observation windows. Existing sample-rate, SOPDT, multi-motor workflow, deadzone and noise-analysis suites were also exercised.

`RunValidatorTest` has seven existing failures because fixtures omit configured output names. An isolated copy of the unchanged HEAD validator reproduced the same seven failing test names. Those fixture issues were not modified as part of the numerical-library replacements.

Final reuse validation: **62 tests passed** across FOPDT resolution/native covariance, sample-rate audit, SOPDT regression, multi-motor validation, repeated deadzone and noise analysis. MATLAB Code Analyzer reported **zero issues** across the six changed implementation/test files checked. `git diff --check` passed.

Balanced-reduction follow-up: **18 order-selection and excitation tests passed**. Tests cover comparable states, a removable weak state, native 5% loss selection, single-state and zero-response models, DC-gain preservation, stable reduced models, retention of the full candidate range, and the existing excitation/richness checks. Code Analyzer reported no issues in the updated class and tests; `git diff --check` passed.

## Second audit pass: resolved findings

Scope: a fresh inventory of the current 177 repository MATLAB files, emphasizing reuse opportunities missed by the first pass. Read implementation and callers; checked native R2026b documentation and ran isolated MATLAB probes. The audit was followed by implementation of all four findings A–D. Original findings and probe evidence are retained below for context.

### A. Torque regression standard error — resolved with lscov

Location: `sys_id/plants/dc_motor_velocity/open_loop/classes/TorqueExperiment.m:396–411`, `fit_velocity_slope`.

The slope is already estimated by native `polyfit`, but its standard error is rebuilt from `std(residual,0)/sqrt(sum(centeredTime.^2))`. `std(residual,0)` uses n−1 normalization, whereas ordinary regression with an estimated slope and intercept uses residual mean square SSE/(n−2). Consequently the reported slope error is too small by approximately sqrt((n−2)/(n−1)). The residual standard deviation itself can remain a descriptive statistic; using it as the regression error estimate is the problem.

Use `[coefficients,standardErrors,mse] = lscov([time,ones(size(time))],velocity)` to obtain both coefficients and coefficient uncertainty natively. Preserve existing behavior for records with fewer than three samples and the separate descriptive residual statistic. Native OLS errors still assume an appropriate residual-noise model; filtered/serially correlated residuals are not automatically made independent by calling lscov.

Probe: a ten-sample noisy line produced the same slope, 3.00364, with both approaches. Current slope SE was 0.0180873; native lscov returned 0.0191845.

Reference: [lscov](https://www.mathworks.com/help/matlab/ref/lscov.html).

### B. Model covariance transformations — resolved with translatecov

Locations:
- `sys_id/open_loop/system_dynamics/FopdtStepResponseFitter.m:153–166`.
- `sys_id/open_loop/system_dynamics/SopdtStepResponseFitter.m:233–247`.

Both routines manipulate the native R/T/Free covariance factors to restore physical gain units. MATLAB already provides `translatecov` specifically for transporting covariance through a model transformation. For example, a transformation based on `setpvec(model,getpvec(model).*parameterScales)` can preserve the idproc parameterization while MATLAB performs covariance propagation.

This is an omission from the first audit: using getcov/setcov is native storage, but implementing the transformation of covariance factors still duplicates native transformation functionality. Retain identifiability and bound-active-fit checks where justified. The later SOPDT uncertainty calculations for derived decay time and bandwidth are a different concern; do not claim translatecov directly returns arbitrary numeric derived-metric errors.

Probe: translatecov preserved the idproc class and correctly mapped gain from 1 to −1000, with gain variance changing from 0.01 to 10000 and the other parameter variances unchanged.

Reference: [translatecov](https://www.mathworks.com/help/ident/ref/translatecov.html).

### C. Filter cascade frequency response — resolved with CTF freqz

Locations:
- `+measurement_filtering/MeasurementFilterCandidates.m:70–77`, `achieved_cutoff`.
- `+measurement_filtering/MeasurementFilterDesigner.m:195–205`, `band_response`.

Both manually multiply a frequency response for every SOS section. R2026b supports the explicit cascaded-transfer-function signature:

```matlab
response = freqz(double(sos(:,1:3)), double(sos(:,4:6)), ...
    "ctf", frequencyHz, sampleRateHz);
```

Unlike the ambiguous one-row `freqz(sos,...)` syntax discussed in the first audit, explicit B/A matrices with the "ctf" flag work for both one and multiple sections. This resolves the earlier reason for retaining those response-product loops. Keep section-specific stability/DC checks where they enforce requirements; this finding targets the frequency-response multiplication only, not the firmware-replay initial-state policy.

Probe: a single-section second-order Butterworth filter and a three-section sixth-order filter gave maximum complex-response differences of zero against the existing section-wise product on a 1001-point grid.

Reference: [freqz CTF syntax](https://www.mathworks.com/help/signal/ref/freqz.html).

### D. Fixed-intercept torque regression — resolved with native backslash

Location: `sys_id/plants/dc_motor_velocity/open_loop/classes/TorqueCharacterizationAnalysis.m:129–136`.

The slope is computed from a manual sum of cross-products divided by a sum of squares. Use native least squares:

```matlab
slope = loadedTorqueNm(:) \ ...
    (loadedSpeedRadPerSec(:)-noLoadSpeedRadPerSec);
```

This retains the measured no-load speed as a fixed intercept. An unrestricted polyfit or fitlm with a free intercept would change the physical contract. Keep the empty/nonfinite/zero-excitation checks. The existing implementation is mathematically ordinary least squares, but native backslash removes duplicated numerical machinery and avoids explicitly forming normal equations.

Reference: [mldivide](https://www.mathworks.com/help/matlab/ref/double.mldivide.html).

### Additional simplification requiring an explicit nonfinite-data contract

`RepeatabilityAnalysis.local_percentile` already calls native `prctile(...,Method="inclusive")` for finite data, but sorts first and then implements a separate interpolation fallback for NaN/Inf to preserve legacy behavior. The finite-input sorting is redundant. Prefer one explicit rule for invalid records (reject or return NaN) and native prctile for valid records, then delete the legacy interpolator. Existing tests require NaN propagation; do not silently replace this with prctile's missing-value omission. This is a contract simplification, not an exact all-input drop-in replacement.

### Rechecked and not flagged as replacements

- `DelayedNonlinearModel` wraps continuous nonlinear grey-box models, not NLARX regressors. Native nk does not replace that wrapper's idnlgrey delay semantics.
- Ringdown code supplies a plant-specific sampled nonlinear recurrence to native lsqnonneg/lsqnonlin. Writing the physics/forward recurrence is not reimplementing an optimizer.
- Per-lag Pearson correlations and fixed-interior lag/gain/offset diagnostics are not equivalent to blindly substituting xcorr/finddelay/alignsignals.
- Scalar RMS, physical torque/power equations, validation policies and candidate ranking are not flagged merely for using arithmetic.

Recommended implementation order: A, B, C, D. A includes a measurable statistical error; B and C delete library functionality previously missed; D is a small numerical cleanup. These findings do not require new wrapper classes or compatibility paths.

### Second-pass implementation and verification

- `TorqueExperiment.fit_velocity_slope` now obtains the slope and its standard error from native `lscov`. The existing pure calculation is now static and can be regression-tested without hardware. Two-sample slopes remain defined with undefined uncertainty; shorter records retain NaN results. Descriptive residual scatter is preserved.
- Both step-response fitters now call `translatecov` to restore physical gain units while retaining the `idproc` model. Removed manual covariance-factor scaling. Identifiability checks and SOPDT derived-metric uncertainty calculations remain.
- Both filter frequency-response products now use explicit native CTF `freqz`. Section stability/DC-gain checks and replay initialization remain.
- Fixed-intercept torque regression now uses native backslash. Its measured no-load intercept is unchanged; finite, nonempty, strictly positive loaded-torque selection supplies the excitation requirement.

**47 affected regression tests passed**, including unit/covariance scaling, zero-delay fits, filter design and torque characterization. The new slope-error regression verifies the n−2 residual degrees of freedom independently of lscov. `git diff --check` passed. The additional percentile/nonfinite-contract simplification was outside these four changes and remains a separate recommendation.
