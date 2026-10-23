# Aeropendulum system identification

From the repository root in MATLAB, run `setup_sys_id_paths`, then
`validate_aeropendulum` or `run_aeropendulum_open_loop`.
System Identification Toolbox and Signal Processing Toolbox are required.
Use the aeropendulum open-loop firmware and a static thrust map from
`sys_id/plants/thrust_stand/thrust_stand_static_map_*.mat`.
The newest map is loaded; supply, motor, propeller and rig must match its calibration.

## Validation

`validate_aeropendulum` runs two stages:

1. Output sanity: a continuous ascending staircase toward a pi/4-radian excursion
   from hanging rest. The measured baseline is around 1.6 rad and pitch decreases
   as the arm rises; targets are relative to that baseline.
2. Step dynamics: the shared FOPDT planner, acquisition and analysis on a bounded
   powered step (1-second baseline, 5-second hold).

The staircase starts with one motor-off baseline, including the firmware startup
prime (512 samples, about 1.71 seconds at 300 Hz). Commands then increase by 1%
full scale (10 us) without intermediate motor-off resets. Flat responses advance
at the minimum observation time (0.4 seconds). Moving responses wait for settling;
continued movement beyond the maximum hold stops the run. Dwell starts at the
actual echoed command. Final recovery returns to motor-off.

The first measured excursion of at least 45 degrees requests cutoff. A positive
45-degree crossing completes the target; a crossing in the opposite direction
fails. Energy, command, unsettled-response or telemetry checks can stop earlier.
The command ceiling is not increased to force the target. With the configured
energy reserve and back-off, the full 45-degree target may be unreachable.
`staircase` configures timing and command lead. `validation.movementDiscovery`
contains the movement/noise and resting-stability thresholds.

Results are exposed as `outputSanity`, `systemDynamics` and
`aeropendulumValidation`. Validation does not identify deadzone or ringdown
parameters, or run noise, repeatability and output-range stages.

## Open-loop identification

The script follows the DC motor stage order:

1. Plant dynamics: a bounded powered step followed by continuous motor-off decay.
   MATLAB peak detection and logarithmic decrement estimate natural frequency,
   damping ratio, gravity gain and damping. Checks run every 2 seconds, stopping
   after two stable estimates with new peaks; 60 seconds is a timeout. `ringdown`
   configures these checks and the initial motor coast-down exclusion.
2. Breakaway: the continuous staircase confirms motion in two measurement windows
   at the same command. A compatible `data/aeropendulum_deadzone.mat` checkpoint
   can restart at the last nonmoving command. It measures pendulum movement onset,
   not unloaded motor spin-up or a hold/release threshold.
3. Datasets: independent training, validation and test pulses at three command
   levels. Each pulse starts at hanging rest. Raw data is checkpointed before
   analysis; these pulse acquisitions check rest and excursion after capture.
4. Richness: block fitting if inputs lack command levels, conditioning or frequency
   excitation, or if output response is too small relative to baseline noise.
   `richness.CheckTable` records results; thresholds are under
   `nonlinearIdentification.richness`.
5. Models: initialize and fit the nonlinear EOM, sigmoid-network NLARX and
   Hammerstein-Wiener candidates. Training fits parameters; validation ranks by
   worst experiment fit, mean fit, then parameter count. Independent test data
   evaluates the winner without refitting or reselection.
6. Uncertainty: compare the best candidate from each family on the same validation
   inputs. `modelUncertainty` reports model-family spread and measured residuals
   over sufficiently excited spectral bins, with per-experiment input/angle ranges.
   Unsupported bins remain NaN. These are empirical discrepancies, not global
   nonlinear frequency responses or certified uncertainty bounds.

Fixed artifacts in `data/` are `aeropendulum_open_loop.mat`,
`aeropendulum_ringdown.mat` and `aeropendulum_deadzone.mat`. They include settings,
raw data and analysis. Model outputs follow the DC motor names: `modelFit`,
`candidateRows`, `bestCandidate`, `best_model` and `worst_case_relative_model_error`.
Compare/residual plots support review; model ranking is not automatic acceptance.
Controller tuning and firmware code generation are not part of this script.

## Physics and model assumptions

Step selection bounds motor work against restoring potential:

`(1 + thrustError) * max(abs(thrust(u) - thrust(off))) * motorArm * thetaLimit`
`<= 0.8 * mass * g * (0.9 * estimatedCOMArm) * (1 - cos(thetaLimit))`.

The shortest COM arm covers ±10% estimation error. Selection reserves 20% of
restoring energy, assumes no damping and backs the command increment off by 15%.
`safeStep.thrustMapRelativeUncertainty` defaults to a 20% upper thrust allowance;
it must cover calibration error and transient overshoot. Continuous staircases
also track cumulative sampled motor work and reserve energy for command lead and
rundown using a lower inertia bound. These host-side checks depend on telemetry,
map and latency assumptions. Inertia and queued commands can carry motion beyond
an observed cutoff; this is not a certified physical angle limit.

The grey-box EOM uses angle, angular rate and actuator-induced acceleration:

```
v = max(0, (command - motorOff)/commandSpan - deadband)
targetAcceleration = linearCommandGain*v + quadraticCommandGain*v^2
angleAcceleration = -gravityGain*sin(angle) - damping*angularRate + actuatorState
actuatorStateRate = (targetAcceleration - actuatorState)/tau
```

The thrust map bounds experiments; it is not used as the fitted actuator law.
Ringdown only seeds gravity and damping. All models use angle relative to the
capture's pre-pulse median and command above motor-off, with zero initial states.
Viscous damping and first-order actuator dynamics are approximations; review
residuals and measured coverage before extending the operating range.

## Manual movement check and tests

`run_aeropendulum_movement_sanity` opens the existing ESC slider and angle plot.
It uses the configured actuator range rather than the thrust-map step ceiling.
MOTOR OFF resets the command; STOP AND SAVE or closing the window records a
motor-off tail. The host checks the excursion limit and a 60-second session cap.
Its queued commands and network delay make this a diagnostic, not an emergency stop.

The plant uses `open_loop/scripts/` for entry points and `open_loop/classes/`
for active acquisition/analysis. The EOM stays at the plant root for `idnlgrey`.
Run hardware-free regression tests with `runtests('tests/aeropendulum')` after setup.
