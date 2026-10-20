# Simulation-error investigation

With `modelFit` and `identification` still in the MATLAB workspace, run:

```matlab
diagnose_dc_motor_model_errors
```

The script is under `sys_id/plants/dc_motor/open_loop/scripts`. It reuses the
existing acquired validation data and fitted candidates; it does not acquire
data, refit, rerank, or generate a controller. It saves the investigation as
`modelFit.SimulationErrorInvestigation` and `simulationErrorInvestigation`.
The normal model-fitting workflow also produces this investigation automatically.

## Comparisons

The family finalists and best eligible validation fits at state orders 1–3 are
compared using `compare(data, model, Inf, options)`. This measures output minus
free simulation, using the same horizon and initial-condition policy across
families. One-step prediction residuals in the existing candidate report remain
separate. Changing a noise model must not improve this zero-state free-simulation
error without changing its deterministic input/output behavior.

Each acquired run and output channel is retained. `InitialCondition="z"` matches
the existing ranking; `InitialCondition="e"` fits initial states to validation
outputs and is a sensitivity check only. A better fit with estimated states is
not new independent evidence of predictive performance and does not establish
that the original mismatch was caused exclusively by initial conditions. Models
with explicit delays may also depend on input prehistory; this investigation
does not estimate arbitrary unknown prehistory or remove output offsets.

Windows are full record, startup, and later record. The default startup split is
5% of each run's samples, an exploratory convention rather than an inferred
settling time. Change `simulationErrorSettings.StartupFraction` and call the
analyzer again to inspect sensitivity; the script itself resets it to 0.05.
For automatic fitting, the optional `DiagnosticStartupFraction` setting overrides
the same default. Window metrics slice the original full simulation without
restarting its state at the window boundary.

## Results

- `Summary`: per-candidate, run, output, initial-state policy, and window RMS,
  bias, normalized RMS, maximum absolute correlations and their lags, correlation
  arrays, and frequency arrays. Normalized RMS always uses the full run's centered
  output RMS as its scale. `FullRecordFitPercent` is repeated for reference;
  it is not a separate fitted score for each window.
- Positive cross lag means `corr(error(t), input(t+lag))`; negative lag compares
  current error to past input. Input correlation peaks report their input channel.
  A maximum across lags is descriptive, not a significance test or proof of
  causation with correlated/chirp inputs. Autocorrelation excludes zero lag.
- Spectra are one-sided rectangular-window FFT energy per bin of demeaned errors.
  DC bias is reported separately. Window lengths set frequency resolution;
  leakage is possible. In-band AC energy fraction uses the configured excitation
  ceiling capped by Nyquist, which is not proof of uniform identification support
  below that ceiling. Short windows may have no nonzero in-band bin.
- `Repeatability`: later-window zero-state errors for identical aligned input
  records. Reports RMS mean error and between-run standard deviation. The raw
  mean-error energy fraction includes finite-repeat noise; it is not a probability
  or an unbiased estimate of systematic error. All acquired runs must be present.
- `Records`: full input, measured output, simulated output, and error trajectories.
- `Failures`: simulation failures keyed by candidate, run, and initial-state
  policy. Undefined correlations, constant errors, short windows, and unresolved
  spectra have explicit availability flags and explanatory notes.

Two figures show initial-state sensitivity and full/later zero-state error ACF,
input correlations, and AC spectra for all acquired runs/channels.

Persistent aligned-run mean errors correlated with past inputs warrant checking
plant mismatch, delays, offsets, nonlinearities, and input-dependent disturbances.
A high ACF alone can reflect colored measurement noise. Compare the actual runs
and frequency content before attributing a cause or adding poles. No new hard
threshold or selection criterion has been introduced.

## Verification

```matlab
addpath(genpath('sys_id'));
results = runtests('tests/sys_id/open_loop/model_fitting');
assertSuccess(results);
```

The new tests cover known initial-state mismatch, continuity across the window
boundary, invariance to a changed noise gain, persistent input-driven gain error,
frequency/energy normalization, aligned/misaligned repeats, unavailable diagnostics,
and the workspace-reuse script with figure generation. All signals in these tests
are synthetic; motor results require running the investigation on acquired data.

[MathWorks compare](https://www.mathworks.com/help/ident/ref/compare.html) documents
infinite-horizon simulation; [compareOptions](https://www.mathworks.com/help/ident/ref/compareoptions.html)
documents zero and estimated initial states.
