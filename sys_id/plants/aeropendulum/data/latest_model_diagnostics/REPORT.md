# Latest powered-model diagnosis

Source: `data/aeropendulum_open_loop.mat` and its candidate checkpoint, analyzed offline without changing the model, acquisition policy, or hardware.

Selected model: physics-informed NLARX na 3, nb 4, delay 44 samples, threshold 85 us above motor-off. Sampling: 200 Hz. Phase boundaries: 2 s motor-off baseline, 4.5 s powered preparation, then 10 s excitation. These phases use the saved profile, not inferred change points.

## Where the error occurs

Mean across five runs per dataset, in degrees. Free simulation keeps its state through the entire original experiment; phases are scored afterward without resetting history. Bias is measured minus simulated output, with negative angles toward horizontal.

| Dataset | Preparation simulation RMS | Excitation simulation RMS | Excitation bias | Excitation one-step RMS |
|---|---:|---:|---:|---:|
| Training | 3.04 | 2.35 | -0.64 | 0.262 |
| Validation | 2.15 | 5.02 | -3.51 | 0.271 |
| Independent test | 2.53 | 2.24 | -0.55 | 0.192 |

Validation excitation accounts for 92.3% of its complete-record simulation-error energy (mean per-run fraction). Baseline error is negligible. Therefore startup alone does not explain the validation failure. Its sustained angle magnitude is underpredicted; the late chirp also produces stronger simulated oscillation than measured response. This suggests powered steady-state and frequency-response mismatch, but does not establish a particular motor-lag mechanism.

One-step prediction uses recent measured outputs every 5 ms. Its low error is compatible with accumulated free-simulation drift; it does not independently validate the actuator model or prove that sensor noise is small.

Complete-record held-out test fit is 78.98% worst / 80.38% mean, compared with 70.52% worst validation fit. Excitation-only phase scores have their own normalization and should not be compared directly with complete-record fit percentages. Baseline fit percentages are uninformative because baseline variation is tiny; use absolute RMS there.

## Measured history dependence near the lower command

At 1090 us:

- Ascending equilibrium sweep: 12.50 degrees from hanging.
- Descending sweep: 0.10 degrees from hanging.
- Training run 1, directly after motor-off: only 0.0145 degrees final preparation shift, and 0.0346 degrees span over the entire 4.5 s preparation.

At 1095 us, direct-start preparation reaches about 12.94 degrees, while the ascending map reports about 15.3 degrees. These filtered measurements do not support a unique static command-to-angle relation near onset. They are consistent with startup/hold history or changing actuator conditions; rotor speed, ESC state, supply effects, and measurement artifacts cannot be distinguished from these channels alone. Do not infer a new physical thrust threshold or discard these captures automatically.

This also explains why a model can predict a response during the 1090 us preparation when the arm barely moves. A single deadzone command cannot encode every observed branch.

## Candidate outcomes

15 scheduled candidates: 7 accepted, 1 rejected by fit screening, and 7 timed out at 300 s. The missing completion messages correspond to timeouts, not completed poor fits. Timed-out candidates include na 3 / nb 4 at delays 42 and 43 and command-memory variants at both delays. Thus the winning delay 44 is the best completed candidate, not a completed comparison of every delay/structure combination.

## Next offline work

1. Compare controlled refits of the same selected structure against this baseline, using training only and validation for selection. Address the measured powered operating points and frequency-response error; do not retune passive mechanics merely to compensate for actuator error.
2. If comparing unfinished structures, rerun a small, predeclared subset with less concurrency or a larger explicit runtime limit. Keep data and search settings recorded; do not interpret timeouts as evidence against those structures.
3. Keep the independent test out of iterative selection. Its results here are diagnostic only.

No new hardware acquisition is required for those comparisons. A later experiment specifically separating startup from already-running behavior would be needed to identify that mechanism physically; these diagnostics do not authorize an automatic hardware run.

Artifacts: `responses.png`, `phase_metrics.csv`, `phase_summary.csv`, `command_residuals.csv`, `preparation_response.csv`, and `final_response.csv`. Command residual grouping uses the contemporaneous command and is descriptive, not a causal/static thrust estimate. The two MATLAB scripts reproduce the analysis; their text logs include candidate outcomes and tables.
