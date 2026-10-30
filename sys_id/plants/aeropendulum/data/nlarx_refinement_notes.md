# Physics-informed NLARX refinement — 2026-10-30

All scores below use zero-state free-run simulation, not one-step prediction.
Training and validation experiments were kept separate. The test set was evaluated
once, after selecting the final model on validation.

| Model | Worst validation fit | Mean validation fit | Free parameters |
| --- | ---: | ---: | ---: |
| Previous: na 2, nb 4, delay 48 | 81.825% | 82.556% | 11 |
| Selected: na 3, nb 4, delay 47 | 92.669% | 93.406% | 12 |

Held-out test: **94.537% worst, 94.875% mean** across five experiments.

## Changes retained in the pipeline

- Add one output-history candidate alongside the existing input-memory candidate.
- Initialize higher output orders from the fitted lower-order model, inserting
  zero weight for the new lag before native `nlarx` refinement.
- Fit NLARX on excitation and accepted ringdown experiments. The long
  `equilibrium_map_training` experiment remains ODE calibration data; its steady
  holds no longer dominate the NLARX objective.
- Keep the existing normalized command and command-square regressors. Additional
  nonlinear gravity, Coulomb friction, cubic command, and combined features did
  not justify retention. Longer input history gave smaller gains with more parameters.

The final candidates were rebuilt from scratch through
`AeropendulumModelCandidates` on the existing measured delay grid (46, 47, 48).
No saved-model seed is required. All three candidates exceeded 92% worst validation
fit and completed within the existing per-candidate runtime limit.

## Saved evidence

`nlarx_refinement_pipeline.mat` contains `result.BestModel`, the final comparison,
candidate outcomes, consolidated search history, the frozen training/validation
signature with fitting sources, and held-out test data. The ranking and search
history are also available as CSV files beside it. Temporary research scripts
were kept outside the repository.

Residuals are not white: maximum normalized residual autocorrelation is 0.6575
(previously 0.3778); maximum input/residual cross-correlation is 0.0034. The gain
is demonstrated in free-run validation and test simulation, not a claim that all
unmodeled dynamics or correlated measurement noise have been eliminated.

The existing `aeropendulum_open_loop.mat` and controller artifacts were not
overwritten. The next pipeline fit uses the updated candidate generation and
initialization. No hardware was operated and no controller was deployed.
