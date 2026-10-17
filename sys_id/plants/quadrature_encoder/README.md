# Quadrature encoder counter

Complete the [shared project setup](../../../README.md) first. The firmware counts one rising edge per channel A pulse, so configure `encoder.countsPerRevolution` to the same 1× count convention used by the DC motor.

Upload the ESP32 firmware over USB:

```sh
firmware/plants/quadrature_encoder/quadrature_encoder_monitor/upload.sh
```

In MATLAB Desktop, set the current folder to the repository root and run:

```matlab
run("sys_id/plants/quadrature_encoder/open_loop/scripts/run_quadrature_encoder_monitor.m")
```

The script connects to the configured TCP endpoint, prompts you to turn the shaft one full revolution, then prints the measured counts per revolution.
