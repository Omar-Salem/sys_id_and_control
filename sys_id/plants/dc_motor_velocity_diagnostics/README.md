### Simultaneous velocity estimator diagnostics

Run `run_dc_motor_velocity_estimator_comparison.m` and follow its prompt to upload
`./upload.sh usb` from
`firmware/plants/dc_motor_velocity_diagnostics/dc_motor_velocity_diagnostics_open_loop`.
This separate plant uses its own firmware and configuration. Its firmware config
defines the expanded output contract and inherits the DC motor hardware settings.
Each of the two acquisitions runs the step profile followed by a bidirectional
ramp (10 seconds per leg, with 2 seconds motor-off before and after the ramp).
Both profiles exercise T, M and hybrid simultaneously from one encoder snapshot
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

Each run also produces six linked time plots: filtered velocities, pulse age/period,
count delta, T/hybrid invalid reasons, estimator weights, and command. Pulse timing
and weights use log scales so short pulse intervals and tiny M weights remain visible;
nonpositive values are omitted on these two panels and validity is shown separately.
Zooming one panel zooms all panels. Steady and step-response metrics use only the
step section; pulse diagnostics and pairwise comparisons include the ramp.

`heldEstimates` records episodes of nonzero raw estimator output while all four
sampled encoder-count words remain unchanged. It reports elapsed observed duration,
last estimate, last pulse age, and whether the episode ends with a changed count,
a stale/no-interval zero, another zero, or the capture ending. Duration starts at
the preceding count snapshot and ends at the last held sample; the exact transition
between samples is unobserved. The longest ten episodes are printed, and the full
table is appended to the evidence MAT file. These are diagnostic observations,
not declarations that the shaft physically stopped. No new firmware is required.
