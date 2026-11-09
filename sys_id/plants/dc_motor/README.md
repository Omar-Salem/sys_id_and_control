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
