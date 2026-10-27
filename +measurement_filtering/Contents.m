% Shared measurement-filter design and firmware generation.
%
% MeasurementFilterDesigner     - Evaluate and rank causal SOS candidates.
% MeasurementFilterCandidates   - Generate low-pass, FIR and notch candidates.
% MeasurementFilterDesignPolicy - Plant-provided evidence and replay contract.
% OperationalNoiseAnalysis      - Measure variation in dynamic noise trials.
% OperationalFilterDesignPolicy - Combine steady and repeated dynamic evidence.
% MeasurementFilterDesignReport - Report candidate checks and design margins.
% MeasurementFilterCodeWriter   - Generate the shared C++ SOS filter header.
%
% Plant acquisition, signal selection and operating-envelope policies belong
% with their plants. This package is available through the repository root.
