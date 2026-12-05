# DC motor position control

This plant uses the same motor wiring as
`dc_motor_velocity`, with unrestricted rotation. Angle is unwrapped radians from
MCU startup, not modulo one revolution. Rebooting establishes a new zero; there
is no homing procedure or travel-limit claim.

The position plant enables PWM across its configured full-scale range of
−255–255. It has no percentage-based operating limit. Validation, probe,
deadzone discovery, noise holds and
range checks exercise both directions. Identification training, validation and
extrapolation datasets alternate fixed-direction runs. Training and validation
use each direction's 25–85% range; extrapolation extends that direction to
25–100%. Every run has motor-off recovery before and after motion.
This keeps a fitted run out of the measured breakaway region while ensuring that
both directions contribute real data to model selection. The velocity plant
retains its own independent configuration and behavior.

Both motor plants select the shared reversible quadrature decoder at
408 decoded transitions/revolution. Position configuration, angle conversion
and controller motion resolution use decoded-transition counts.
Upload the corrected firmware and
rerun validation before identification; older captures remain unchanged.

Complete the [shared project setup](../../../../README.md) first. Run shell commands from the repository root and run `setup_sys_id_paths` before MATLAB commands.

## 1. Upload position open-loop firmware

```sh
firmware/plants/dc_motor_position/dc_motor_position_open_loop/upload.sh usb
```

Close the serial monitor before MATLAB acquisition. Both upload scripts accept
`usb` (also `serial`) or `ota`, defaulting to `ota`. Use USB for the first flash;
OTA connects to `dc-motor-position.local`. Angle measurement has no velocity-estimator selector.

## 2. Validate the position measurement

```matlab
run('sys_id/plants/dc_motor_position/open_loop/scripts/run_dc_motor_position_validation.m')
```

This uses the same `run_plant_validation` runner as the velocity plant. The
position policy checks filtered-angle direction and resolvable motion, fits the
finite pulse probe, audits motor-transient sampling, measures repeated motor-off and powered noise
holds, checks motor-off drift and motion-rate stability, and compares repeated bidirectional trajectories relative to each run's first
recorded angle. These five repeats use the same five-second bounded two-tone
stimulus and 25–85% command envelope as the velocity plant, spanning all
configured directions. Each run's encoder angle is referenced to its first
measured sample. Identification datasets instead use one direction per powered
run while retaining both directions across the runs. Each repeat's motion is
represented by filtered-angle increments over `ceil(Tau/Ts)` samples, using the
same measured motor-transient interval as position model assessment. Every run
must match the other four runs at the configured 80% minimum fit for both
whole angle and motion increments. Both checks include the full recorded
motor-off recovery before and after excitation. The full-angle fit, motion
increment fit, response-span noise and worst-run deviation all gate validation;
the motor plants share the 80% fit and 10% deviation requirements. Failure of
any check rejects validation. No trend is removed from the measured angles;
returning to the starting angle is not required. The identification prerequisite
re-evaluates saved repeatability with the current plant policy; historical
verdicts are not upgraded automatically.
Before qualification, `Repeatability.Diagnostics.Plant` retains full-run travel
and its powered-startup and motor-off contributions. The recorded command is
attributed to the interval ending at its measurement, matching firmware logging.
Validation and model selection both require whole-angle and motion-increment
fits to meet 80%. Validation repeatability is a prerequisite for modeling; it
cannot guarantee that a later acquired dataset admits a model with the required
structure, causality and fit.
The range stage reports terminal motion rate and measured excursion across the
same command staircase used for velocity characterization, with finite holds and the declared unrestricted rotation; it does not infer mechanical limits.
Recovery segments cover motor-transient decay without waiting for angle settling.
The script saves successful or failed evidence, including retained captures, to
`data/dc_motor_position_validation.mat` and raises the recorded failure after saving.

## 3. Identify the plant and generate its controller

```matlab
run('sys_id/plants/dc_motor_position/open_loop/scripts/run_dc_motor_position_open_loop.m')
```

The probe applies a finite single-direction transient probe followed by motor-off. It
fits the measured filtered angle with MATLAB's integrating `P1DI` process model.
It estimates startup dynamics from the stationary baseline and single-direction pulse,
then checks simulation fit against the entire single-direction pulse and motor-off record.
It never waits for angle settling. The residual motor time constant sets the
excitation reference and velocity-decay segments, not a fictitious position
settling time or finite position DC gain.

Both motor entry scripts use the same `run_identification` sequence:
probe, bidirectional deadzone/stiction discovery, native friction-kernel verification,
training/validation/extrapolation acquisition, model selection and controller gates.
Deadzone motion is measured from filtered angle differences over a motor-transient
window; the finite position itself is never treated as a velocity or DC gain.
Verified discovery exports this plant's `dc_motor_position_deadzone_parameters.txt`.
The closed-loop build requires its complete measured calibration, including the
motion observation window; velocity calibration is not substituted.

Discovery retains search captures as well as final sweeps. The active direction's start
floor covers its largest confirmed observed breakaway; its hold floor covers the
largest observed hold. Compensation parameters for the disabled direction are zero,
not mirrored measurements. The shared velocity-plant firmware kernel and acquisition
protocol support paired raw/conditioned experiments with diagnostic `appliedPwm`.
These experiments do not authorize identification when repeatability fails.
Directional reports group nominal requested PWM; with conditioning enabled, use
`appliedPwm` to audit the actual driver magnitude.

The shared workflow then acquires training, validation and extrapolation runs.
Each dataset alternates forward and reverse runs. Training and validation use
one direction's 25–85% range per powered run; extrapolation uses 25–100%. Every
run returns through motor-off recovery before and after motion. Runs retain the measured startup-relative angle; model
datasets subtract each run's first filtered angle sample and record those offsets.
Transfer-function and state-space fitting use zero initial states, matching the
verified motor-off start and the zero-state validation contract.

The existing transfer-function, ARX and state-space families are fitted to angle
itself. The transfer function fixes its continuous denominator constant at zero;
ARX constrains the sum of its denominator coefficients to zero; state space fixes
its position mode at z=1. All finalists must retain exactly one integrator with
strictly stable remaining modes. The same model-structure assessment is applied
before controller robustness checks. Candidate qualification additionally checks
filtered-angle increments over the fitted transient time scale on every validation
run, using the existing fit baseline. This score is reported separately from the
angle fit so long travel cannot hide poorly modeled motion. No velocity fit is substituted for angle
identification.

Set up a supported host C compiler with `mex -setup C` and `mex -setup C++` before generation.

Tuning, robustness, MCU deployment readiness and generated-code replay use the
same `run_identification` workflow as the velocity plant. Controller code
is generated only after the measured position model passes those gates.
Evidence is saved to `data/dc_motor_position_open_loop.mat`. The same primary
file retains acquired probe and identification data if a subsequent fit or
acceptance check fails.

## 4. Upload and control position

After identification has generated the position controller:

```sh
firmware/plants/dc_motor_position/dc_motor_position_closed_loop/upload.sh usb
```

Close the serial monitor and run:

```matlab
run('control/plants/dc_motor_position/scripts/run_dc_motor_position_reference.m')
```

Enter a target below the measured angle, in radians from startup. The
controller can apply reverse effort or brake; it cannot return to a higher angle
or correct overshoot by moving forward. A zero target remains enabled, but cannot
return a shaft at a negative angle to startup zero. **Stop**, closing the UI, or disconnecting the client disables motor
actuation; it does not command a return to zero. The position stream uses `CLP2`,
which the velocity client rejects, and connects to `dc-motor-position.local`.
Filtered angle and applied reference are logged from the same control tick.
Friction compensation uses the sign of target error and motion derived from the
same filtered-angle sample history. Within one encoder quantum of the target it
adds no minimum-effort floor; the generated controller still determines holding
effort. Stop disables actuation independently of the target.

## Hardware validation status

A retained failed position probe can be replayed independently of later stages.
`DcMotorPositionValidationReplayTest` still requires a successful complete validation
for its full-workflow check. The updated powered-noise, staircase and deadzone
stages require new real captures. `DcMotorPositionReplayTest` requires complete
real identification evidence. Failed captures do not establish plant qualification. Existing velocity captures are not
position evidence. Firmware builds and MATLAB code analysis do not establish
position tracking performance or safe operation of a mechanically limited rig.

Identification requires a saved, passed validation verdict whose full resolved
configuration matches the active configuration. Missing, failed or incompatible
evidence stops identification before hardware acquisition and leaves existing
identification evidence untouched. Rerun validation after configuration changes.
Saved verdicts without the current repeatability qualification must also be rerun;
a historical short-profile pass cannot authorize identification.

Controller publication now requires composed runtime verification, in addition to
the numerical generated-PID comparison. Host replay compiles the actual generated
C PID and the firmware's shared control runtime, enable/reset state, friction
compensation, final stop interlock and integer PWM conversion. It uses unchanged
recorded filtered identification samples with explicit host reference/stop commands;
sensor traces are neither fabricated nor resampled. Five independent validation
runs must cover upper and lower command limiting, recovery, error-sign changes,
stop, re-enable/reset and zero target. For this experiment the upper command limit is
zero; an error-sign change must never produce forward actuation.
Position zero remains an enabled hold target; velocity zero disables actuation.

The combined report is stored in `controller_verification.mat` with numerical
checks, scenario coverage and verified runtime sources, and in the identification
artifact as `controllerVerification`. Failure keeps existing generated firmware
sources intact. This is software replay, not closed-loop hardware qualification or
an ESP32 scheduling guarantee. Position verification requires its own measured
friction calibration and fitted controller; velocity evidence cannot substitute.

The shared motor closed-loop task checks timer release counts and completes each enabled update before the next configured control deadline. A skipped release or late update stops the actuator, latches timing-fault evidence in controller telemetry, prints the missed-release count and elapsed microseconds to serial, and closes the active stream. References are rejected until firmware restart; reconnecting does not clear the fault. This detects overruns when the control task executes; it is not an independent watchdog for a hung task.

Position recovery is measured from the probe's motor-off tail rather than inferred only from powered startup. The terminal filtered angle must remain within one encoder quantum over the powered-decay observation window; the last resolved departure from that stationary band determines recovery. This measured recovery feeds the existing experiment timing. Before identification data reaches fitting, each run must contain complete motor-off observation windows and initial/final motion below the measured deadzone stopped threshold. Failed recovery retains the acquired identification data and rejects the run before model search. A longer recovery does not establish that powered and motor-off behavior share one linear model.

The shared motor driver targets the TB6612FNG. A zero command sets both direction inputs HIGH, selecting the datasheet's explicit short-brake state independently of PWM. This same command is used for motor-off experiment segments, control output zero, and stops. Hardware evidence recorded with the former LOW/LOW stop must be reacquired after uploading this firmware; replaying it cannot verify the changed electrical braking behavior.
