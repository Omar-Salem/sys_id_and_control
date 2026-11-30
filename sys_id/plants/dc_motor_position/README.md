# DC motor position control

This plant uses the same motor wiring and encoder resolution as
`dc_motor_velocity`, with unrestricted rotation. Angle is unwrapped radians from
MCU startup, not modulo one revolution. Rebooting establishes a new zero; there
is no homing procedure or travel-limit claim.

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
finite pulse probe, audits motor-transient sampling, measures motor-off noise and
drift, and compares repeated reversing trajectories relative to each run's first
active angle. The range stage reports measured excursion under finite command
holds and the declared unrestricted rotation; it does not infer mechanical limits.
Recovery segments cover motor-transient decay without waiting for angle settling.
The script saves successful or failed evidence, including retained captures, to
`data/dc_motor_position_validation.mat` and raises the recorded failure after saving.

## 3. Identify the plant and generate its controller

```matlab
run('sys_id/plants/dc_motor_position/open_loop/scripts/run_dc_motor_position_open_loop.m')
```

The probe applies finite forward and reverse pulses followed by motor-off. It
fits the measured filtered angle with MATLAB's integrating `P1DI` process model.
It estimates startup dynamics from the stationary baseline and forward pulse,
then checks simulation fit against the entire reversing record. This prevents
directional/coast mismatch from hiding the startup lag in a global angle loss.
It never waits for angle settling. The residual motor time constant sets the
excitation reference and velocity-decay segments, not a fictitious position
settling time or finite position DC gain.

The shared workflow then acquires training, validation and extrapolation runs.
Each excitation is paired with its opposite time reverse to balance quantized
command impulse. This limits ideal linear-model drift but does not guarantee
return to the original angle under friction or disturbances. Runs retain the
measured startup-relative angle; model datasets subtract each run's first
filtered angle sample and record those offsets.

The existing transfer-function, ARX and state-space families are fitted to angle
itself. The transfer function fixes its continuous denominator constant at zero;
ARX constrains the sum of its denominator coefficients to zero; state space fixes
its position mode at z=1. All finalists must retain exactly one integrator with
strictly stable remaining modes. The same model-structure assessment is applied
before controller robustness checks. No velocity fit is substituted for angle
identification.

Set up a supported host C compiler with `mex -setup C` before generation.

Tuning, robustness, MCU deployment readiness and generated-code replay use the
same `run_linear_identification` workflow as the velocity plant. Controller code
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

Enter a finite target in radians from startup. Positive and negative targets
are absolute in that startup coordinate. A zero target actively returns to and
holds zero. **Stop**, closing the UI, or disconnecting the client disables motor
actuation; it does not command a return to zero. The position stream uses `CLP2`,
which the velocity client rejects, and connects to `dc-motor-position.local`.
Filtered angle and applied reference are logged from the same control tick.

## Hardware validation status

A retained failed position probe can be replayed independently of later stages.
`DcMotorPositionValidationReplayTest` still requires a successful complete validation
for its full-workflow check; `DcMotorPositionReplayTest` requires real identification
evidence. Failed captures do not establish plant qualification. Existing velocity captures are not
position evidence. Firmware builds and MATLAB code analysis do not establish
position tracking performance or safe operation of a mechanically limited rig.
