# Thrust stand static map

Complete the [shared project setup](../../../../README.md) first. Run shell commands from the repository root and use MATLAB Desktop.

## 1. Configure the plant

Set the MCU host, ESC pin and operating limit, and pulse-width increment in `firmware/plants/thrust_stand/config.json`.

## 2. Upload the mapper firmware

Connect the ESP32 over USB and run this after changing the thrust-stand configuration, including ESC limits:

```sh
firmware/plants/thrust_stand/upload.sh usb
```

Wait for the serial monitor to open, then exit it with **Ctrl+C**.

## 3. Enter thrust readings and fit the map

In MATLAB, set the current folder to the repository root and run:

```matlab
run("sys_id/plants/thrust_stand/run_thrust_stand_static_map.m")
```

On connection, MATLAB checks that the firmware's compiled ESC limits match `config.json` and stops before the sweep if they differ. The firmware holds each commanded ESC pulse width until MATLAB sends another command. MATLAB prompts for the thrust reading immediately after each command is applied, then returns the ESC to minimum after you enter a value. Enter `q` to stop. After a nonzero reading, reset/tare the scale and press Enter to continue; a zero reading skips that pause. After all levels, it validates the entries and plots the measurements with a deadband-aware shape-preserving piecewise cubic fit. It saves a MAT file with the fit and validation details, a CSV file with the measurement table, and a PNG of the plot in `sys_id/plants/thrust_stand/`. If initial readings are zero, the map is held at zero through the last such command, then fits the remaining readings. If the first reading is positive, the measurements do not establish a deadband; if all readings are zero, the fit remains zero. The fit maps ESC pulse width (us) to thrust (N).

`aeropendulum_eom` takes eight positional `idnlgrey` parameters, with no `FileArgument`: damping, thrust time constant, and local thrust gain are estimated; mass, center-of-mass arm, pivot inertia, motor moment arm, and `inputTrimUs` are fixed. The ODE uses an affine thrust response around `inputTrimUs` and does not use the static thrust map. Its thrust state is the change from trim thrust. The EOM hard-codes its torque direction signs and standard gravity. Mark parameters 4–8 fixed in `spec.Parameters`, validate command and trim ranges before estimation, and constrain damping and thrust gain to be nonnegative and thrust time constant to be positive.
