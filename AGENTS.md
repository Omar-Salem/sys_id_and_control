# Repository instructions

- Before proposing architecture, declaring a gap, or changing behavior, inspect the current implementation and its callers. Verify what already exists, cite the relevant code when explaining findings, and reuse it before proposing new machinery. Do not infer missing behavior from conversation history alone.
- Before the first edit, state the existing entry points and caller chain being reused. For any proposed new file, class or protocol, explain from inspected code why the existing path cannot meet the requirement. At final review, check the diff against these instructions and run `python3 tests/check_repository_rules.py`; report failures and unverified behavior explicitly. This check covers mechanical rules only; it does not replace inspection and architectural review.
- Extend the active end-to-end workflow for the requested behavior; do not create a parallel pipeline, sidecar model, alternate artifact, or plant-specific orchestration to avoid updating the existing contract and its callers. Do not substitute another model family to avoid extending the active one. Trace acquisition, dataset preparation, fitting, validation and consumers before implementing; remove superseded paths in the same change.
- Do not add configuration fields or extra waits for implementation convenience. Reuse existing timing, events and plant parameters unless a new independent requirement demonstrably needs another setting.
- Stick to what the user explicitly asks for. Do not expand scope, add features, or make unrelated changes on your own.
- Classes under `sys_id/open_loop` must not contain plant-specific logic. Keep plant-specific behavior under the corresponding plant directory.
- Never use `isfield` or `nargin`.
- Follow clean code and SOLID principles. Keep implementations minimal and reuse existing MATLAB functionality and established plant patterns.
- Use filtered outputs for control, protection, model fitting, experiment decisions and response validation.
- Raw outputs are diagnostic only, including sensor-freshness checks, noise analysis and filter-design replay. They must not replace the filtered measurement in operational paths.
- Always expose and consume the filtered output channel. With no active filter, that channel passes the measurement through unchanged.
- Keep the primary filtered measurement first in the output contract. Mark raw auxiliary channels with `signalRole: diagnostic`; exclude them from identification datasets and operational response checks for every plant.
- Feed the same filtered sample to logging and protection; do not take a separate raw sensor reading for a decision.

Prefer deletion and reuse over abstraction.
- Implement only current requirements.
- No backward compatibility, fallbacks, optional arguments, or schema detection unless explicitly requested.
- Use one explicit contract; update every caller when it changes.
- Reuse existing shared code and the DC motor pattern before adding code.
- No new file, class, wrapper, configuration, or helper unless its necessity is demonstrated.
- Remove superseded code in the same change.
- Before finishing, review the diff and delete anything unnecessary.
- Avoid magic numbers. Centralize repeated numerical assumptions and calculations by meaning in their owning code, and update every caller. Keep plant-specific thresholds and parameters under the corresponding plant; reuse existing configuration and policies before adding anything new. Derive statistical quantities with MATLAB functionality where available. Do not merge unrelated values merely because their numbers match, or obscure standard mathematical constants and indexing with unnecessary abstractions.

- Never use synthetic data, fabricated measurements, simulated sensor records, or synthetic fixtures in this repository. Tests must use recorded real hardware experiment data. Missing captures must fail explicitly; do not generate substitutes or silently skip tests.

## Required regression gate

- Before completing any code change, run `tests/run_tests.sh /absolute/path/to/matlab`. This runs repository rules and the complete recorded-hardware test suite. A selected subset is diagnostic only and does not satisfy the gate.
- Never report a change ready while any test fails or is incomplete, including missing real hardware captures. Do not invent identities, responses, timing records, or replace a required fixture with a latest-run file.
- Commits use the same gate through `.githooks/pre-commit`; configure `core.hooksPath` to `.githooks` and `test.matlab` to the installed MATLAB executable.
