# Real hardware regression inputs

Each plant retains one latest validation run and one latest open-loop run:

- `sys_id/plants/<plant>/data/<plant>_validation.mat`
- `sys_id/plants/<plant>/data/<plant>_open_loop.mat`

Tests read these canonical files directly through `hardware_fixture`. New runs
replace their predecessors, including failed runs. There are no frozen copies or
historical versions of these two run types. Tests never fall back to an older
passing run, fabricate measurements or silently skip missing required evidence.

Closed-loop telemetry and auxiliary experiments are outside this history limit.
Their existing recording workflows remain supported. Reviewed auxiliary test
captures under `hardware/` retain their SHA-256 entries in `hardware/manifest.json`.
They do not replace the latest validation/open-loop files.

Interactive replay uses the latest validation's actual TCP trace. Current evidence
supplies acquisition, dataset, fitting and validation regression coverage; tests
that depended solely on a historical validation/open-loop run are retired.
