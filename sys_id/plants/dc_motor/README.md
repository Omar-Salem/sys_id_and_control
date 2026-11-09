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

Run `run_dc_motor_velocity_comparison.m` to compare T, M and hybrid using normal
DC motor open-loop firmware. Follow the upload prompt for each estimator and
close the serial monitor before continuing. Each method runs the same steps and
bidirectional ramp once; keep the supply and load unchanged between captures.
Only filtered velocity and applied command are plotted and retained in
`data/velocity_comparison.mat`, saved after each run. One figure has two panels: staircase above and ramp below. Each overlays all
three methods, with a different color per method. Each panel starts its time axis at zero. These are separate physical runs, so differences also
include motor and supply variation. No additional smoothing is applied.
