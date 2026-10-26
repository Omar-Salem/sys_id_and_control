# Repository instructions

- Never use `isfield` or `nargin`.
- Follow clean code and SOLID principles. Keep implementations minimal and reuse existing MATLAB functionality and established plant patterns.
- Use filtered outputs for control, protection, model fitting, experiment decisions and response validation.
- Raw outputs are diagnostic only, including sensor-freshness checks, noise analysis and filter-design replay. They must not replace the filtered measurement in operational paths.
- Always expose and consume the filtered output channel. With no active filter, that channel passes the measurement through unchanged.
- Keep the primary filtered measurement first in the output contract. Mark raw auxiliary channels with `signalType: diagnostic`; exclude them from identification datasets and operational response checks for every plant.
- Feed the same filtered sample to logging and protection; do not take a separate raw sensor reading for a decision.
