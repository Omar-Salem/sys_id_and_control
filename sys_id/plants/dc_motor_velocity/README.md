# DC motor velocity control

Complete the [shared project setup](../../../../README.md) first. Run shell commands from the repository root and use MATLAB Desktop.

## 1. Upload open-loop firmware

Connect the ESP32 over USB and run:

```sh
firmware/plants/dc_motor_velocity/dc_motor_velocity_open_loop/upload.sh usb hybrid
```

Wait for the serial monitor to open, then exit it with **Ctrl+C**.

## 2. Validate the velocity measurement

In MATLAB, run from the repository root:

```matlab
setup_sys_id_paths
run('sys_id/plants/dc_motor_velocity/open_loop/scripts/run_dc_motor_velocity_validation.m')
```

This uses the shared `run_plant_validation` workflow with velocity policies and
retains real captures and failure details before reporting a failed validation.
Both motor plants use full quadrature decoding at 408 counts/revolution.
Velocity estimators use that scale for count differences. Period-based estimation
times a complete four-transition cycle between matching A/B phases, avoiding
speed ripple from unequal edge spacing; reversals invalidate the period until a
new complete cycle is observed. Upload matching firmware and rerun validation and
identification; historical 102-count captures retain their original units and
configuration and cannot qualify this decoding change.
Repeatability uses the shared bounded two-tone input for five seconds per run,
within 25–85% of the configured forward command range. The five measured runs
must meet the configured normalized fit, response-span noise, and worst-run
deviation limits.
Confirm the MCU joined Wi-Fi and the configured host and port are reachable.

## 3. Identify the motor and generate the controller

Run:

```matlab
run("sys_id/plants/dc_motor_velocity/open_loop/scripts/run_dc_motor_velocity_open_loop.m")
```

Both motor plants now use the same probe, deadzone/stiction discovery, dataset
acquisition and controller-generation sequence. Discovery is replayed through the
actual firmware friction kernel before its measured calibration is exported.
The calibration includes `MOTION_WINDOW_SAMPLES`, derived from measured dynamics;
regenerate older calibration files rather than supplying default or mirrored values.
Directional start floors use the largest confirmed breakaway from search and final
sweeps; hold floors use the largest measured final-sweep hold. Noise and stopped
thresholds remain independently measured. No guessed PWM margin is added.
The position runtime allocates its measured motion window before acquisition;
its controller target/error guards remain unchanged.

Open-loop protocol 5 uses a 22-byte request header, including a uint16 calibration
payload length. Empty calibration requests raw commands. A measured motor
calibration supplies the uint32 motion-window length and eight single-precision
friction parameters. The shared MCU kernel conditions commands using the same
filtered sample that is logged. Zero command always stops; conditioning preserves
command direction. `appliedPwm` records the actual integer driver command as a
diagnostic channel, excluded from identification and response validation.

Noise validation includes explicit motor-off and powered holds.

This runs the open-loop experiments and readiness checks, then generates the dynamics cache, deadzone parameters, and closed-loop controller code. Controller code generation proceeds only when deployment readiness passes.
Set up a supported host C compiler with `mex -setup C` and `mex -setup C++` before generation.
Before replacing the firmware's generated sources, the pipeline compiles the generated
C and firmware adapter on the host and compares every output sample with normal-mode
single-precision Simulink. The test covers baseline, upper/lower saturation holds,
reversal and recovery, and fails if those scenarios are not reached or the generated
output leaves the configured limits. Each sample must satisfy
`abs(generated - simulink) <= absoluteToleranceOutputSpanFraction * actuatorSpan + relativeTolerance * abs(simulink)`.
The tolerances, phase duration and demand levels are under
`controller.generatedCodeVerification` in the plant configuration. The report,
inputs and both output traces are saved as `controller_verification.mat` alongside
the exported sources; a failed report remains in the temporary build's
`verified_sources` directory. A failure stops the pipeline before export. Final readiness is recorded in
`deploymentReadiness.ControllerIsDeploymentReady` after replay passes. This checks the tested host execution;
it does not establish processor timing or equivalence over every operating condition.

## 4. Upload and run closed-loop firmware

Upload over OTA while the ESP32 is on the network, or use USB:

```sh
firmware/plants/dc_motor_velocity/dc_motor_velocity_closed_loop/upload.sh ota
```

Then run the reference UI in MATLAB:

```matlab
run("control/plants/dc_motor_velocity/scripts/run_dc_motor_velocity_reference.m")
```

The slider, Stop button, response plot and performance summary share one window.
Release the slider to apply a new reference; dragging previews the value. On Stop,
`closedLoopRun` and `performance` remain in the workspace and are saved with the
configuration and calibrated reference limits to `data/dc_motor_velocity_closed_loop.mat`.

The **Trajectory tracking** summary supports frequent changes. The whole recording is scored
without shifting or discarding transients: time within a fixed speed-error tolerance,
RMS error normalized by the calibrated full operating speed span, time-weighted
95th-percentile absolute error, average absolute error, IAE and PWM saturation.
`controller.performance.trackingBandFraction` sets the fixed tolerance (2% of that
span by default); the panel shows its value explicitly in rad/s. No time-in-band
acceptance percentage is imposed.
Tracking lag is a diagnostic delay-only correlation estimate over a fixed common
interior. Only recorded measurements are interpolated onto the median telemetry
cadence for that calculation. The search extends to the measured open-loop settling
time; a boundary estimate is flagged, and unresolved lag is unavailable. It is not a
physical transport-delay estimate and never shifts the error-scoring traces.

The MATLAB client and firmware use telemetry protocol version 2, schema `CLD2`:
each 16-byte record contains a uint32 MCU timestamp in microseconds followed by
single-precision filtered velocity, applied reference and commanded PWM. All four
values are captured from the same controller tick. The UI and metrics use actual
MCU time, including timestamp rollover, rather than treating telemetry as 300 Hz.
The network stream reports snapshots at roughly 100 Hz; maximum telemetry gaps are
reported and events between snapshots are not observable. Rebuild/upload the
closed-loop firmware before using this client. A completed run on the intended
hardware and load is required to assess actual controller performance.

## Recorded experiment evidence

`run_dc_motor_velocity_validation.m` saves configuration, raw captures, metrics and its
save timestamp to `data/dc_motor_velocity_validation.mat`, including failed validation runs.
A completed `run_dc_motor_velocity_open_loop.m` saves acquisitions, fitted models, uncertainty
and controller readiness to `data/dc_motor_velocity_open_loop.mat`. Both files are tracked.
Run `runtests('tests','IncludeSubfolders',true)` after project setup to replay these
real records. Replaying saved measurements does not run a fresh hardware experiment.

Identification requires a saved, passed validation verdict whose full resolved
configuration matches the active configuration. Missing, failed or incompatible
evidence stops identification before hardware acquisition and leaves existing
identification evidence untouched. Rerun validation after configuration changes.

Controller publication now requires composed runtime verification, in addition to
the numerical generated-PID comparison. Host replay compiles the actual generated
C PID and the firmware's shared control runtime, enable/reset state, friction
compensation, final stop interlock and integer PWM conversion. It uses unchanged
recorded filtered identification samples with explicit host reference/stop commands;
sensor traces are neither fabricated nor resampled. Five independent validation
runs must cover limiting, recovery, reversal, stop, re-enable/reset and zero target.
Position zero remains an enabled hold target; velocity zero disables actuation.

The combined report is stored in `controller_verification.mat` with numerical
checks, scenario coverage and verified runtime sources, and in the identification
artifact as `controllerVerification`. Failure keeps existing generated firmware
sources intact. This is software replay, not closed-loop hardware qualification or
an ESP32 scheduling guarantee. Position verification requires its own measured
friction calibration and fitted controller; velocity evidence cannot substitute.

The shared motor closed-loop task checks timer release counts and completes each enabled update before the next configured control deadline. A skipped release or late update stops the actuator, latches timing-fault evidence in controller telemetry, prints the missed-release count and elapsed microseconds to serial, and closes the active stream. References are rejected until firmware restart; reconnecting does not clear the fault. This detects overruns when the control task executes; it is not an independent watchdog for a hung task.

The shared motor driver targets the TB6612FNG. A zero command sets both direction inputs HIGH, selecting the datasheet's explicit short-brake state independently of PWM. This same command is used for motor-off experiment segments, control output zero, and stops. Hardware evidence recorded with the former LOW/LOW stop must be reacquired after uploading this firmware; replaying it cannot verify the changed electrical braking behavior.
