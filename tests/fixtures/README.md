# Real hardware regression inputs

`hardware/manifest.json` pins each recording's SHA-256. `hardware_fixture` fails
when an input is absent or changed. Test runs never update these files or use
latest-run data as a substitute.

`transport/dc_motor_velocity_timestamp_rollover.mat` preserves the fifteen real
identification runs from the 2026-12-01 velocity identification failure. The final
run crosses the MCU's uint32 microsecond-counter rollover. The fixture retains
the recorded configuration, protocol, dynamics, raw runs and source save time;
it does not mark the failed identification as passed. Regression replays the
original commands and measurements through acquisition, dataset construction and
profile plotting to verify continuous elapsed time across rollover.

The `sys_id/plants` snapshots are byte copies of real experiment files collected
when this gate was added. A failed or incomplete experiment remains failed or
incomplete; a snapshot does not upgrade its qualification. The position validation
snapshot was subsequently replaced with the actual complete validation captured on
2026-11-30 using the non-blocking acquisition sender.

`interactive/dc_motor_position_output_range.mat` retains an actual protocol-5
OutputRange stage, its full three-output transport run, projected operational
output, TCP exchanges, firmware log and host timing. Its source probe/noise/sanity
and their original validation timestamp/firmware identity are explicit; this is
not evidence that a whole new validation passed. The wire recorder serializes
typed writes exactly as sent and preserves actual sensor records.
`interactive/dc_motor_position_zero_complete.mat` records a real motor-off stream
that reaches its requested sample count without callback cancellation.
`interactive/dc_motor_position_recovery_complete.mat` records real zero-command
recovery and completion. `interactive/dc_motor_position_contract_rejection.mat`
records a real MCU greeting rejected before commands because the requested sample
rate deliberately differs from the running configuration. These are observed
exchanges, not generated packets. The `transport` logs retain the real blocked
writer/command-underrun failure that prompted the sender correction.

Offline tests execute the production interactive session and adaptive validation.
Recorded read boundaries, command bytes and receive timing are preserved. This is
host-loop regression coverage, not emulation or timing qualification of the ESP32.
The shared firmware sender is compiled separately and exercised by these actual
hardware exchanges. A command-queue underrun occurred on the first range attempt;
the motor stopped and that failed attempt was not substituted for a complete run.

`interactive/dc_motor_position_rejected_identification.mat` is the unchanged real
identification capture inspected after the short validation passed. Its five
identical long chirp commands produce differing filtered-angle trajectories.
The position validation regression replays those actual runs. Their filtered-angle
increments repeat at a worst leave-one-run-out fit of 92.09%, above the configured
80%, despite accumulated angle drift. The older short validation is historical
evidence; it cannot authorize identification under the current contract.

`interactive/dc_motor_position_repeatability_rejection.mat` retains the fresh
complete validation attempt under the longer profile. The actual hardware run
stopped at repeatability (20.86% worst leave-one-run-out fit versus 80% required).
The current replay qualifies its filtered-angle increments at 92.68% and verifies
that the full lifecycle reaches interactive output coverage. It deliberately
stops there: this historical failed run has no matching range capture. The real
wire fixture separately exercises complete adaptive coverage.

To update an input, record the real experiment, review its provenance and outcome,
copy it deliberately, then update its manifest hash. Do not regenerate responses,
attach invented firmware identities, silently skip tests or substitute another plant.

`encoder/quadrature_reversals.mat` is required for decoder regression and is
currently missing. It must contain real, complete A/B observations: `States`
(uint8, A in bit 1 and B in bit 0), `TimestampsUs` (uint32), and independently
recorded full-quadrature `ReferenceCounts` (int64), all column vectors. Include
`ReturnIndices` (pairs of sample indices independently verified to represent the
same physical shaft position), `RevolutionIntervals` (start index, end index,
signed number of physically marked revolutions), and `CountsPerRevolution`.
The capture must exercise actual short reversals in both directions. Reference
counts and return labels must not be derived from the decoder under test. The
MEX replay uses the production decoder header; no generated edge sequences,
fabricated measurements, or Arduino sensor stubs are used. Missing evidence fails
the gate explicitly.

`interactive/dc_motor_position_friction_comparison.mat` freezes the real 41-capture
breakaway discovery and five alternating raw/conditioned chirp pairs. Regressions
rerun discovery and compile the production friction kernel to verify applied PWM
against recorded filtered measurements, including the command/measurement interval
alignment. Both comparison groups failed qualification: worst leave-one-run-out
fit was 3.07% raw and 42.52% conditioned (80% required); worst span deviations were
20.73% and 13.31% (5% allowed). The historical parent validation remains failed.

Position repeatability uses unchanged real filtered-angle increments over the
measured transient interval. Recorded net drift and whole-angle qualification
remain diagnostic; no return-to-start tolerance or detrended sensor data is used.

`interactive/dc_motor_position_motion_validation.mat` is a byte copy of the real
complete validation performed with motion-increment qualification. All stages
passed with one verified firmware identity. Worst motion repeatability was 97.24%
against the unchanged 80% requirement; whole-angle repeatability was 54.81% and
remains diagnostic. The regression replays the complete lifecycle, including the
actual output-range TCP exchange, then verifies the identification prerequisite
against this current saved verdict. No failed historical verdict was upgraded.
