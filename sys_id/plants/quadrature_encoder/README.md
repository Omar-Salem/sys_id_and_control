# Quadrature encoder counter

Complete the [shared project setup](../../../README.md) first. The firmware counts every valid A/B quadrature transition. Both DC motor plants use 408 decoded transitions per revolution; use this same counting convention when interpreting the monitor's measured counts per revolution.

Upload the ESP32 firmware over USB:

```sh
firmware/plants/quadrature_encoder/upload.sh
```

In MATLAB Desktop, set the current folder to the repository root and run:

```matlab
run("sys_id/plants/quadrature_encoder/open_loop/scripts/run_quadrature_encoder_monitor.m")
```

The script connects to the configured TCP endpoint, prompts you to turn the shaft one full revolution, then prints the measured counts per revolution.
