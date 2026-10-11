# Thrust stand static map

Complete the [shared project setup](../../../../README.md) first. Run shell commands from the repository root and use MATLAB Desktop.

## 1. Configure the plant

Set the MCU host, hardware pins, HX711 calibration factor, and ESC operating limit in `firmware/plants/thrust_stand/config.json`. The sweep hold duration, command increment, and repeat count are in `sys_id/open_loop/plants/thrust_stand/config.json`.

## 2. Upload the mapper firmware

Connect the ESP32 over USB and run:

```sh
firmware/plants/thrust_stand/thrust_stand_static_map/upload.sh usb
```

Wait for the serial monitor to show the Wi-Fi connection, then exit it with **Ctrl+C**.

## 3. Run the map

In MATLAB, set the current folder to the repository root and run:

```matlab
run("sys_id/open_loop/plants/thrust_stand/scripts/run_thrust_stand_static_map.m")
```

The script reports progress and saves the raw acquisitions and plateau summary under `sys_id/open_loop/plants/thrust_stand/data/`.

The MAT file also contains `thrustMapFitNewton`, a shape-preserving piecewise cubic fit from ESC pulse width (us) to thrust (N). Pass it as the final argument to `aeropendulum_eom`; its `thrustAccelerationPerNewton` parameter converts the thrust change from `inputTrim` into angular acceleration. The EOM rejects commands or trim values outside the measured map range.
