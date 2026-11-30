# Real hardware regression inputs

`hardware/manifest.json` pins each recording's SHA-256. `hardware_fixture` fails
when an input is absent or changed. Test runs never update these files or use
latest-run data as a substitute.

The `sys_id/plants` snapshots are byte copies of real experiment files collected
when this gate was added. A failed or incomplete experiment remains failed or
incomplete; a snapshot does not upgrade its qualification. The position validation
snapshot was subsequently replaced with the actual complete validation captured on
2026-11-30 using the non-blocking acquisition sender.

`interactive/dc_motor_position_output_range.mat` contains that complete position
validation and the actual OutputRange TCP reads/writes, receive times, firmware log,
and host timing trace. The wire recorder serializes typed writes exactly as sent;
it does not derive or generate sensor records. All stages have one firmware identity.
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
The shared firmware sender is compiled separately and was exercised by the full
hardware validation used for this fixture.

`interactive/dc_motor_position_rejected_identification.mat` is the unchanged real
identification capture inspected after the short validation passed. Its five
identical long chirp commands produce differing filtered-angle trajectories.
The position repeatability regression replays those actual runs and requires
rejection before model fitting. The older short validation is historical evidence;
it cannot authorize identification under the current qualification contract.

`interactive/dc_motor_position_repeatability_rejection.mat` retains the fresh
complete validation attempt under the longer profile. The actual hardware run
stopped at repeatability (20.86% worst leave-one-run-out fit versus 80% required).
The end-to-end replay requires that same rejection before interactive coverage;
the earlier wire fixture separately exercises the complete adaptive coverage stage.

To update an input, record the real experiment, review its provenance and outcome,
copy it deliberately, then update its manifest hash. Do not regenerate responses,
attach invented firmware identities, silently skip tests or substitute another plant.
