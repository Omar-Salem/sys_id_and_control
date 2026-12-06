# Quadrature encoder counter

Set the encoder pins and Wi-Fi endpoint in `config.json`, add Wi-Fi credentials as described in the [shared setup](../../../README.md), and connect the encoder to the ESP32. Upload with:

```sh
firmware/plants/quadrature_encoder/upload.sh
```

The counter uses the shared `Encoder` implementation and counts every valid A/B
quadrature transition. Retracing a transition subtracts the count it added. The
firmware streams one signed transition count per line over TCP at the configured
sample rate. Both DC motor plants use 408 transition counts per revolution.
Velocity period estimation measures a complete four-transition cycle between
matching A/B phases. Self-balancing encoders retain their channel-A rising-edge
calibrations.
Two-bit state jumps cannot resolve the skipped displacement and are not counted;
they invalidate pulse timing. Direction changes also invalidate timing until a
new complete same-direction cycle establishes another period.

Read the count stream from a terminal with:

```sh
nc quadrature-encoder.local 4210
```
