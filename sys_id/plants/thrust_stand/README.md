# Thrust stand static map

Complete the [shared project setup](../../../../README.md) first. Run shell commands from the repository root and use MATLAB Desktop.

## 1. Configure the plant

Set the MCU host, ESC pin and operating limit in `firmware/plants/thrust_stand/config.json`. Set `manualThrustMap.commandIncrementUs` and `manualThrustMap.scaleResolutionGrams` in `sys_id/plants/thrust_stand/config.json`.

Electrical configuration is inherited from `firmware/plants/aeropendulum/config.json`: SDA 21, SCL 22, INA226 address `0x40`, 8 A calibration range and a 0.01 ohm shunt. Both plants use the same sensor library, calibration, units and sampling rate. Measure the ESC supply through the INA226; bus voltage is supply voltage at the sensor, not the shunt voltage drop.

The stand continuously streams MCU timestamps, applied ESC pulse width, `busVoltageVolts` (V) and `currentMilliamps` (mA), during acquisition, including the settling dwell and manual scale-entry window. MATLAB saves this stream in `ElectricalTelemetry` in each acquisition/checkpoint MAT file. Each entered thrust reading records a settled electrical window, its mean bus voltage/current, spread and source sample bounds. Dwell timing starts from the MCU command echo. Entry time is the latest observed MCU sample when Record is clicked; samples received afterward are excluded from that reading's average. Bus voltage has the `disturbance` role and current the `auxiliary` predicted-output role, matching the aeropendulum. The thrust map remains a nominal command-to-thrust map; collect new paired hardware captures before assessing voltage dependence.

After the existing settling dwell, acquisition records the settled interval until the manual thrust entry. It averages the recorded electrical samples in that interval, with no additional averaging setting or extra wait. The interval must contain at least two samples, the same applied command and no sampling gap; otherwise acquisition fails explicitly. The summary sample count counts logged packets, not statistically independent ADC conversions.

`PairedReadings` retains each measured command/thrust/mean-voltage/mean-current tuple and its source sample bounds; `static_thrust_map_paired_readings.csv` exports them without grouping away supply variation. The main map CSV also includes command-level voltage/current means. Inferred zero-thrust levels carry no fabricated electrical measurements. Static calibration still fits the nominal command-to-thrust map, with electrical conditions preserved alongside it; manual scale entries do not support transient thrust identification or an unmeasured supply-voltage law.

Both plants log at the configured MCU rate (currently 200 Hz). The INA226 uses continuous bus/shunt conversion, 1100 microseconds per conversion and 16-sample averaging: one electrical update takes about 35.2 ms, so consecutive logged samples can repeat register values. Bus and current registers are read sequentially, not as simultaneous ADC conversions. Initialization/calibration failure, invalid electrical reads or telemetry queue overflow stop the ESC. No sensor telemetry uses Serial.

Rebuild the firmware and use the updated MATLAB scripts together. The stand uses the same versioned `OpenLoopCommandServer` / `OpenLoopExperimentRunner` protocol and `acquisition.Firmware` transport as the other actuator plants. The channel contract carries uint32 microseconds, uint16 applied command and two float32 outputs in bus-voltage/current order. There is no separate thrust-stand command/acknowledgement protocol. Shared firmware logs and host timing logs are available for connection failures. Both interactive captures retain the shared protocol startup command lead during streaming; a transfer chunk size is not the command lead. Closing acquisition stops the runner even with commands queued.

## 2. Upload the mapper firmware

Connect the ESP32 over USB and run this after changing the thrust-stand configuration, including ESC limits:

```sh
firmware/plants/thrust_stand/upload.sh usb
```

Wait for the serial monitor to open, then exit it with **Ctrl+C**.

## Electrical-only sanity sweep

With the current firmware uploaded, run:

```matlab
run("sys_id/plants/thrust_stand/open_loop/scripts/run_thrust_stand_electrical_sweep.m")
```

This sweeps up and down using the configured ESC limits and `manualThrustMap.commandIncrementUs`, `cycles` and `settlingTimeSeconds`. It plots applied command, bus voltage and current continuously, without requesting thrust readings or updating the thrust map. The dwell is a configured hold, not a declaration that electrical readings have settled; the capture retains INA226 averaging lag.

Close the plot or press Ctrl+C to stop. Completion, cancellation and errors return the ESC to its minimum command and save the available stream to `electrical_sweep.mat` and `electrical_sweep.csv`. The MAT file records whether all commands completed. These plots are a visual sanity check, not an automatic electrical calibration or pass/fail test.

## 3. Enter thrust readings and fit the map

In MATLAB, set the current folder to the repository root and run:

```matlab
run("sys_id/plants/thrust_stand/open_loop/scripts/run_thrust_stand_static_map.m")
```

On connection, MATLAB validates the shared firmware protocol, sampling rate, plant identity and ordered channel contract. Firmware enforces its compiled ESC limits; rebuild after changing them. Acquisition runs five powered minimum-to-maximum-to-minimum cycles, configured by `manualThrustMap.cycles`. The motor stays powered between levels; it stops on completion, cancellation or failure. Do not tare while powered. Close the reading window or press Ctrl+C to stop. Enter each reading in the window and click **Record (g)** only after the scale has settled. Entry is enabled after the configured dwell; acquisition continues while you enter the value. `manualThrustMap.settlingTimeSeconds` is a minimum dwell (initially 2 seconds), not an automatically verified settling time: establish an appropriate value experimentally before collecting calibration data.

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
