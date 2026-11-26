# Thrust stand static map

Complete the [shared project setup](../../../../README.md) first. Run shell commands from the repository root and use MATLAB Desktop.

## 1. Configure the plant

Set the MCU host, ESC pin and operating limit in `firmware/plants/thrust_stand/config.json`. Set `manualThrustMap.commandIncrementUs` and `manualThrustMap.scaleResolutionGrams` in `sys_id/plants/thrust_stand/config.json`.

The INA226 uses SDA 21, SCL 22, address `0x40`, an 8 A calibration range and a 0.01 ohm shunt, configured in the firmware plant config. Initialization or calibration failure leaves the ESC stopped. Current (mA) and shunt voltage (mV) use 16-sample on-chip averaging. Each command acknowledgement carries those two measurements, which MATLAB displays; these snapshots are taken when the command is acknowledged, before the settling dwell, and are not saved in the thrust map. Rebuild the firmware and use the updated MATLAB script together (TSC3/TSA3 protocol).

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

On connection, MATLAB checks that the firmware's compiled ESC limits match `config.json`. Acquisition runs five powered minimum-to-maximum-to-minimum cycles, configured by `manualThrustMap.cycles`. The motor stays powered between levels; it stops on completion, cancellation or failure. Do not tare while powered. Enter `q` to stop. Enter each reading only after the scale has settled. `manualThrustMap.settlingTimeSeconds` is a minimum dwell (initially 2 seconds), not an automatically verified settling time: establish an appropriate value experimentally before collecting calibration data.

Each cycle and every entered reading is saved. The nominal map uses the mean at each command; its uncertainty envelope includes the scale resolution and the maximum observed deviation from that mean. Repeatability standard deviation and the signed upward-minus-downward difference are exported. Peak readings provide drift checks without interrupting the sweeps. Independent intermediate-command prediction checks must pass before the accepted map is replaced.

Equal thrust at adjacent commands is allowed. The resolution report lists observed powered plateaus, including saturation, without attributing them to the ESC or scale. A usable map requires at least three positive thrust levels distinguishable at the configured scale resolution. Small differences within that resolution do not count as separate levels.

The fit is a deadband-aware PCHIP mapping pulse width (us) to nominal thrust (N). Equal adjacent measured values yield a flat segment. Between different sampled values, the curve is an interpolation, not proof that every additional microsecond increases thrust. The calibration grid does not identify an ESC's internal command quantum. Independent intermediate-command readings check the interpolation; their errors are saved separately and do not automatically reject the measured calibration.

The script saves a MAT file with the fit and validation details, a CSV measurement table, and a PNG plot in `sys_id/plants/thrust_stand/`. Initial zero readings establish a flat deadband through the last zero command. A positive first reading does not establish a deadband. All-zero data is rejected as unresolved.

The aeropendulum physics-informed NLARX consumes the accepted static map as
its fixed command-to-thrust relationship. Pendulum captures identify the thrust
history gains and delay; the settled scale readings do not identify actuator
transients. Complete calibration and independent verification before running the
[aeropendulum workflow](../aeropendulum/README.md). Use the same motor, propeller
and ESC settings under comparable supply conditions.
