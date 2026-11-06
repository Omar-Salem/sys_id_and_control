# Thrust stand static map

Complete the [shared project setup](../../../../README.md) first. Run shell commands from the repository root and use MATLAB Desktop.

## 1. Configure the plant

Set the MCU host, ESC pin and operating limit in `firmware/plants/thrust_stand/config.json`. Set `manualThrustMap.commandIncrementUs` and `manualThrustMap.scaleResolutionGrams` in `sys_id/plants/thrust_stand/config.json`.

## 2. Upload the mapper firmware

Connect the ESP32 over USB and run this after changing the thrust-stand configuration, including ESC limits:

```sh
firmware/plants/thrust_stand/upload.sh usb
```

Wait for the serial monitor to open, then exit it with **Ctrl+C**.

## 3. Enter thrust readings and fit the map

In MATLAB, set the current folder to the repository root and run:

```matlab
run("sys_id/plants/thrust_stand/open_loop/scripts/run_thrust_stand_static_map.m")
```

On connection, MATLAB checks that the firmware's compiled ESC limits match `config.json` and stops before the sweep if they differ. One timed reading is taken per level; repeated readings are temporarily disabled. After each entered reading, MATLAB returns the ESC to minimum and advances without another Enter confirmation. Enter `q` to stop. Monotonicity and powered reference-drift checks remain active; per-level uncertainty uses the scale resolution.

Equal thrust at adjacent commands is allowed. The resolution report lists observed powered plateaus, including saturation, without attributing them to the ESC or scale. A usable map requires at least three positive thrust levels distinguishable at the configured scale resolution. Small differences within that resolution do not count as separate levels.

The fit is a deadband-aware PCHIP mapping pulse width (us) to nominal thrust (N). Equal adjacent measured values yield a flat segment. Between different sampled values, the curve is an interpolation, not proof that every additional microsecond increases thrust. The calibration grid does not identify an ESC's internal command quantum. Independent intermediate-command readings check the interpolation; their errors are saved separately and do not automatically reject the measured calibration.

The script saves a MAT file with the fit and validation details, a CSV measurement table, and a PNG plot in `sys_id/plants/thrust_stand/`. Initial zero readings establish a flat deadband through the last zero command. A positive first reading does not establish a deadband. All-zero data is rejected as unresolved.

The aeropendulum uses the static thrust map only for conservative experiment
bounds and the operating-limit audit. Nonlinear model fitting estimates the
actuator response from pendulum captures independently of this map; see the
[aeropendulum workflow](../aeropendulum/README.md).
