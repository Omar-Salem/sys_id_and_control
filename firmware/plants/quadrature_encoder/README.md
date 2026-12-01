# Quadrature encoder counter

Set the encoder pins and Wi-Fi endpoint in `config.json`, add Wi-Fi credentials as described in the [shared setup](../../../README.md), and connect the encoder to the ESP32. Upload with:

```sh
firmware/plants/quadrature_encoder/upload.sh
```

The counter uses the shared `Encoder` implementation and counts every valid A/B
quadrature transition. Retracing a transition subtracts the count it added. The
firmware streams one signed transition count per line over TCP at the configured
sample rate. The DC motor position plant uses 408 transition counts per revolution. The
velocity plant retains 102 channel-A rising edges per revolution and measures
pulse periods between those rising edges. Self-balancing encoders also retain
their channel-A rising-edge calibrations.
Two-bit state jumps cannot resolve the skipped displacement and are not counted;
they invalidate pulse timing. Direction changes also invalidate timing until two
consecutive same-direction transitions establish another period.

Read the count stream from a terminal with:

```sh
nc quadrature-encoder.local 4210
```
