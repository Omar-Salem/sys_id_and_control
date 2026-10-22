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

The script runs three cases in order:

1. **Motor A only:** motor B is commanded to zero.
2. **Motor B only:** motor A is commanded to zero.
3. **Simultaneous:** both motors receive the same command.

Each case uses `run_motor_validation` from
`sys_id/plants/dc_motor/open_loop/functions/` with the same six stages:
output sanity, step-response dynamics, noise, sample-rate audit, repeatability,
and output range. Only the active motors are subjected to response checks. Every
experiment retains all two-input, three-output records, including the inactive
wheel and pitch. Simultaneous excitation requires equal active command limits.

Results are stored separately in `validationCases.MotorAOnly`,
`validationCases.MotorBOnly`, and `validationCases.Simultaneous`. Each has `Passed`,
`Failure`, and `RawRuns` fields. When a case fails, its remaining stages are skipped,
its raw data and any completed stages are retained, and the script proceeds to
the next case. `validationSummary` reports the status and failed stage of all
three cases. Validation thresholds are unchanged. The shared workflow's default
behavior still throws on failures for callers such as DC motor validation.

Figures include the case and output names. Noise and sample-rate checks use each
active wheel's own fitted dynamics. Simultaneous repeatability uses the larger
bandwidth, and repeatability/range timing uses the longer settling time.
The fitted responses describe the corresponding isolated or simultaneous drive.

The original workspace aliases (`motorValidation`, `outputSanity`, `systemDynamics`,
`noiseProfile`, `sampleRateAudit`, `repeatability`, and `outputRange`) refer to the
simultaneous case. A stage that was not completed has an empty result. For example:

```matlab
% Inspect the motor A staircase recorded with motor B commanded to zero.
stepRunA = validationCases.MotorAOnly.RawRuns.OutputSanity{1};
inputA = stepRunA.u(:, 1);
inputB = stepRunA.u(:, 2); % zero for the entire isolated-A experiment
velocityA = stepRunA.y(:, 1);
velocityB = stepRunA.y(:, 2);
pitchRad = stepRunA.y(:, 3);

% Both fitted gains, when the simultaneous dynamics stage completed.
if ~isempty(validationCases.Simultaneous.SystemDynamics)
    motorAGain = validationCases.Simultaneous.SystemDynamics(1).Gain;
    motorBGain = validationCases.Simultaneous.SystemDynamics(2).Gain;
end
```

Pitch is recorded as an auxiliary output; it is not subjected to wheel-velocity
checks. The DC motor validation script also uses the shared workflow, preserving
its single-motor results and auxiliary raw output.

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
