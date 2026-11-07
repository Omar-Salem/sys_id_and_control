### Simultaneous velocity estimator diagnostics

Run `run_dc_motor_velocity_estimator_comparison.m` and follow its prompt to upload
`./upload.sh usb` from
`firmware/plants/dc_motor_velocity_diagnostics/dc_motor_velocity_diagnostics_open_loop`.
This separate plant uses its own firmware and configuration. Its firmware config
defines the expanded output contract and inherits the DC motor hardware settings.
Two acquisitions exercise T, M and hybrid simultaneously from one encoder snapshot
per tick, with separate instances of the existing measurement filter. The first
output is filtered hybrid velocity; all other channels are diagnostic only.

The capture includes filtered and unfiltered estimates, hybrid's T branch, count
delta, pulse period/age/direction, pulse validity flags, T/M weights, actual tick
interval and nominal estimator interval. M and hybrid retain the controller's
nominal interval. Standalone T and hybrid T invalid-reason codes are `0` valid,
`1` no pulse interval, `2` stale pulse. Standalone T uses four pulse periods for
staleness; hybrid also applies its existing 100 ms minimum.

The signed encoder count is transmitted losslessly as four low-to-high 16-bit
words of its two's-complement representation. Snapshot `micros()` is transmitted
as low/high 16-bit words; subtract modulo 2^32 across wraparound. Pulse age and
period are float diagnostics (large values may round). Packet timestamps and
command echoes are also retained in each raw capture.

Each completed acquisition is saved to `sys_id/plants/dc_motor_velocity_diagnostics/data/velocity_estimator_diagnostics.mat`,
with `diagnosticRuns`, configuration, phase definitions and filtered method views.
Pairwise disagreement uses simultaneous samples. Encoder pulse evidence can
explain estimator zeros and stale detection; it cannot establish physical motion
below encoder resolution or detect missed encoder edges without a reference.
