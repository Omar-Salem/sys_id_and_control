# Offline powered-model investigation

The existing acquisition and fitting stage caches were preserved. No hardware was operated.

## Search and selection

Twenty-six additional variants were attempted using the cached training and validation records: expanded command history, earlier command taps, cubic thrust, angle-dependent thrust, nonlinear powered damping, constrained actuator-state models, equilibrium-map constraints, and per-run hanging-reference calibration. Twenty-four completed; two reached the existing 300-second candidate limit. The original twelve candidates were retained as references. The per-run-baseline experiment used recalibrated records and was assessed separately rather than mixed into the common-data selection.

The existing paired repeatability rule selected the 22-parameter longer-command-history model. The highest validation score belonged to a 31-parameter model; it was not selected because the extra improvement fell within the measured repeatability margin (0.03505 NRMSE).

| Metric | Original | Selected longer history |
| --- | ---: | ---: |
| Worst validation fit | 84.04% | 85.22% |
| Worst cached test fit | 86.67% | 87.95% |
| Mean cached test fit | 87.22% | 88.72% |
| Maximum validation spectral discrepancy on common supported bins | 52.61% | 49.35% |

The structural choice was frozen before the new candidate's test evaluation. The test set was not used to choose variants. The existing pipeline had evaluated its original model on these test records previously; this is a cached test comparison, not a newly acquired independent experiment.

The longer-history candidate also supports additional frequency bins; its maximum relative measurement discrepancy over its own support is 85.66% at 14.13 rad/s. The common-support comparison must not be interpreted as a global reduction to 49.35%. Weak family disagreement remains large (248.14% at 6.11 rad/s); it is reported separately from measurement discrepancy.

Model-only checks at every stable measured command (1000–1155 us) produced finite step/return responses and returned to within 0.017 degrees of hanging. These checks do not establish hardware safety or a robust uncertainty bound.

## Findings

- Longer command history produced a modest improvement across validation and cached test records.
- A cubic command term alone was negligible; added complexity did not consistently improve generalization.
- Hard constraints from the static map reduced validation performance (best tested map-constrained variant: 81.73%). Passive ringdown plus a simple actuator pole was insufficient; allowing powered damping and stiffness reached 83.72%.
- Per-run rest calibration reached 82.92%; it did not resolve the powered-response bias.
- Remaining bias, transient shape errors, and high-frequency discrepancies require a targeted fresh measurement rather than further adaptive selection on the same records.

## Next hardware operation

Run `sys_id/plants/aeropendulum/open_loop/scripts/run_aeropendulum_powered_dynamics_check.m` when the rig is ready.

The script uses existing protected acquisition and filtered measurements. It plans five repeats of:

`1000 → 1108 → 1124 → 1140 → 1124 → 1108 → 1000 us`

Each level lasts twice the accepted powered settling time, about 8.90 seconds. Each trial is about 62.3 seconds, plus hanging-rest checks. The host filtered-angle ceiling is the configured acquisition ceiling (37 degrees), below the controller ceiling. Results are saved per trial in `data/powered_dynamics_check`; completed trials are reused. Rejected captures retain evidence separately and are not marked complete. No hardware capture has been started.

These repeated plateaus and transients will compare equilibrium bias, powered dynamics and repeatability in one session. They do not replace a subsequent broadband validation if high-frequency behavior remains unresolved.

## Artifacts

- `selected_model.mat`: provisional selected model, validation/test metrics, ranking and separate uncertainty components.
- `reproduced_model.mat`: integrated fitter reproduction; worst validation fit matched the experimental candidate exactly (85.2238%).
- `candidate_ranking.csv`, `selection.txt`: ranking, frozen test comparison and model-only checks.
- `*iterations.txt`: experimental fitting results, including failures/timeouts.
- `excitation_analysis.txt`, `diagnostics.png`: original residual investigation.

The provisional model is stored separately. Existing `stage_cache/fitting.mat`, prediction and uncertainty caches were not replaced.

## Verification

The physical-regressor, nonlinear-comparison and nonlinear-uncertainty regression suites passed. Code Analyzer found no issues in the changed production MATLAB files or physical-regressor tests. The comparison test file retains its three pre-existing analyzer findings; no new findings were introduced. `git diff --check` passed.

The hardware script planning section was executed without entering its acquisition loop. The selected model predicts a 35.02-degree peak for the planned sequence, below the 37-degree host ceiling. This is a model-only check; the existing filtered-measurement protection remains active during capture. The planned command vector and predicted response are saved in `hardware_plan.mat` and shown in `hardware_plan.png`.
