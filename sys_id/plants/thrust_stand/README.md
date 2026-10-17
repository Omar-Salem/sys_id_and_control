# Thrust stand static map

Complete the [shared project setup](../../../../README.md) first. Run shell commands from the repository root and use MATLAB Desktop.

## 1. Configure the plant

Set the MCU host, hardware pins, voltage-divider values, ESC operating limit, hold duration, and pulse-width increment in `firmware/plants/thrust_stand/config.json`.

## 2. Upload the mapper firmware

Connect the ESP32 over USB and run:

```sh
firmware/plants/thrust_stand/upload.sh usb
```

Wait for the serial monitor to open, then exit it with **Ctrl+C**.

## 3. Enter thrust readings and fit the map

In MATLAB, set the current folder to the repository root and run:

```matlab
run("sys_id/plants/thrust_stand/run_thrust_stand_static_map.m")
```

The script commands each configured ESC level for the configured hold duration, then prompts you to enter the measured thrust in grams. Read the thrust while the command is active. The ESC returns to minimum before the prompt; MATLAB repeats the prompt until you enter one finite, nonnegative value. Enter `q` to stop. After all levels, it validates the entries, plots the measurements with a shape-preserving piecewise cubic fit, and saves the raw runs, table, and `thrustMapFitNewton` under `sys_id/plants/thrust_stand/data/`. The fit maps ESC pulse width (us) to thrust (N).

`aeropendulum_eom` takes nine positional `idnlgrey` parameters, with no `FileArgument`: damping and thrust time constant are the first two parameters; the fixed parameters are mass, center-of-mass arm, pivot inertia, motor moment arm, the map's `breaks`, the map's `coefs`, and thrust at `inputTrimUs`. The EOM hard-codes its torque direction signs and standard gravity. Mark parameters 3–9 fixed in `spec.Parameters`, validate command and trim ranges before estimation, and constrain damping to be nonnegative and thrust time constant to be positive.
