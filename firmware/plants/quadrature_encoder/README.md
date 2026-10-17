# Quadrature encoder counter

Set the encoder pins and Wi-Fi endpoint in `config.json`, add Wi-Fi credentials as described in the [shared setup](../../../README.md), and connect the encoder to the ESP32. Upload with:

```sh
firmware/plants/quadrature_encoder/quadrature_encoder_monitor/upload.sh
```

The decoder uses both channels to determine direction and counts only rising edges on channel A. This matches the DC motor encoder convention of 102 counts per revolution. The firmware streams one signed count per line over TCP at the configured sample rate. GPIO 34 and 35 do not provide internal pull-ups on the ESP32, so use external pull-ups with these default pins.

Read the count stream from a terminal with:

```sh
nc quadrature-encoder.local 4210
```
