# DC motor closed loop

Complete the [shared project setup](../../../../README.md) first. Run shell commands from the repository root and use MATLAB Desktop.

## 1. Upload open-loop firmware

Connect the ESP32 over USB and run:

```sh
firmware/plants/dc_motor/dc_motor_open_loop/upload.sh usb hybrid
```

Wait for the serial monitor to open, then exit it with **Ctrl+C**.

## 2. Check MATLAB can reach the MCU

In MATLAB, set the current folder to the repository root and run:

```matlab
setup_sys_id_paths
cfg = config.ProjectConfig.build_cfg("firmware/plants/dc_motor/config.json");
probe = tcpclient(cfg.mcu.host, cfg.mcu.port, "Timeout", cfg.mcu.timeoutSeconds);
clear probe
pause(5.1)
disp("MATLAB connected to the DC motor MCU.")
```

If the check fails, confirm the ESP32 joined Wi-Fi and that the host and port in `firmware/plants/dc_motor/config.json` are reachable.

## 3. Identify the motor and generate the controller

Run:

```matlab
run("sys_id/plants/dc_motor/open_loop/scripts/run_dc_motor_open_loop.m")
```

This runs the open-loop experiments and readiness checks, then generates the dynamics cache, deadzone parameters, and closed-loop controller code. Controller code generation proceeds only when deployment readiness passes.
Set up a supported host C compiler with `mex -setup C` before generation.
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
firmware/plants/dc_motor/dc_motor_closed_loop/upload.sh ota
```

Then run the reference UI in MATLAB:

```matlab
run("control/plants/dc_motor/scripts/run_dc_motor_velocity_reference.m")
```

Velocity estimator diagnostics use the separate [dc_motor_velocity_diagnostics plant](../dc_motor_velocity_diagnostics/README.md).

### Controller-facing velocity comparison

Run `run_dc_motor_velocity_comparison.m` and follow the normal-firmware upload
prompt for T, M and hybrid. Each method runs one bidirectional ramp, with 10 seconds
per leg and 2 seconds motor-off before and after. Keep the supply and load unchanged.

One figure shows T and hybrid together in the top panel, and M alone below.
Only filtered velocity and command are plotted, with no added smoothing.
`detectionReport` gives the time from first nonzero command to the first filtered
output exceeding 0.1 rad/s in magnitude, separately for each startup direction.
The threshold is editable in the script. Missing detections or output already
above threshold at command onset are marked explicitly, with NaN delay.
These are command-relative observations, not physical motion detection accuracy.
Captures and the small report are saved to `data/velocity_comparison.mat`.

## Recorded experiment evidence

`run_dc_motor_validation.m` saves configuration, raw captures, metrics and its
save timestamp to `data/dc_motor_validation.mat`, including failed validation runs.
A completed `run_dc_motor_open_loop.m` saves acquisitions, fitted models, uncertainty
and controller readiness to `data/dc_motor_open_loop.mat`. Both files are tracked.
Run `runtests('tests','IncludeSubfolders',true)` after project setup to replay these
real records. Replaying saved measurements does not run a fresh hardware experiment.
