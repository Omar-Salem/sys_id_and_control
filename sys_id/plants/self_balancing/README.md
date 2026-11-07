# Self-balancing motor validation

From the repository root in MATLAB:

```matlab
setup_sys_id_paths;
run("sys_id/plants/self_balancing/open_loop/scripts/run_self_balancing_validation.m");
```

Use the `firmware/plants/self_balancing/self_balancing_open_loop` firmware.
The MATLAB config extends `firmware/plants/self_balancing/config.json`, so the
endpoint, sample rate, command limits, and wire channel order stay consistent.
Validation noise and spike thresholds are in this plant's MATLAB `config.json`.

The script tests motor A with motor B commanded off, then motor B with motor A
commanded off. It uses `run_motor_validation`
from `sys_id/plants/dc_motor/open_loop/functions/` for output sanity, dynamics,
sample-rate audit, noise, repeatability and output range. Each wheel is analyzed
in its own acquisitions. Both encoder channels are still recorded.

Velocity sampling follows the DC motor firmware: the configured nominal sample
interval feeds each estimator, and each motor has a separate instance of the
shared measurement filter. With no generated filter, the filtered channel passes
through unchanged. The five output columns are:

1. Filtered motor A velocity (`motorAVelocity`).
2. Filtered motor B velocity (`motorBVelocity`).
3. Pitch (`pitchAngle`).
4. Raw motor A velocity estimate (diagnostic only).
5. Raw motor B velocity estimate (diagnostic only).

Rebuild and flash firmware before using this five-output contract. Response
validation uses the filtered wheel channels; raw velocities are diagnostic only.
The shared filter checks its generated sample rate against the active plant rate.

`motorValidation(1)` and `motorValidation(2)` contain each motor's `Passed`,
`Failure`, completed stage results and `RawRuns`. On failure, subsequent stages
for that motor are skipped and captured data is retained; the other motor is
still tested. `validationSummary` reports both results.
Errors and figures identify the corresponding motor command and output.
The workspace also exposes `outputSanity`, `systemDynamics`, `noiseProfile`,
`sampleRateAudit`, `repeatability`, and `outputRange` as cells indexed by motor.

```matlab
staircase = motorValidation(1).RawRuns.OutputSanity{1};
velocityA = staircase.y(:, 1); % filtered
velocityB = staircase.y(:, 2); % filtered
rawVelocityA = staircase.y(:, 4); % diagnostic
rawVelocityB = staircase.y(:, 5); % diagnostic
```

BMI160 sensing is currently disabled with `SELF_BALANCING_ENABLE_BMI160=0` in
the self-balancing firmware's `platformio.ini`. Initialization and pitch reads
are skipped, and the third output contains a **zero placeholder**, not a pitch
measurement. Set the flag to `1`, rebuild, and flash to restore pitch sensing.
The two-input, three-output wire format stays the same in either mode.

The integration tests use simulated acquisition and do not contact hardware:

```matlab
setup_sys_id_paths;
addpath("tests/sys_id/open_loop/validation");
results = run(matlab.unittest.TestSuite.fromClass(?MotorValidationWorkflowTest));
assertSuccess(results);
```
