%% validate_encoder_velocity_estimator_v010_mt_method_audit_bulk_tcp.m
% Version: v010
%
% Full specialized validator for an encoder-based velocity estimator.
% This script is intentionally separate from the plant-agnostic SysID pipeline.
%
% Purpose:
%   - Generate a full suite of encoder/velocity validation command experiments.
%   - Send each experiment to firmware using the same bulk TCP transaction style
%     as the master acquisition path.
%   - Receive one packed encoder-velocity sample per command sample.
%   - Validate timing, command echo, encoder count integrity, delta-count integrity,
%     velocity/count consistency, estimator validity, true no-motion behavior,
%     M/T method-code selection, T-method pulse timing, method switching,
%     windowed velocity/count integral consistency, and estimator lag.
%
% Firmware response sample schema, one row per sample:
%   sampleIndex
%   timestampUs
%   commandEcho
%   encoderCount
%   deltaCount
%   velocityRadPerSec
%   velocityMethod
%   estimatorValid
%   dtUs
%
% Bulk TCP protocol per experiment:
%   MATLAB -> firmware:
%       uint32 little-endian requestMagic
%       uint16 little-endian protocolVersion
%       uint16 little-endian commandSampleBytes
%       uint32 little-endian commandSampleCount
%       uint32 little-endian endianMarker
%       uint32 little-endian schemaId
%       full command vector in cfg.actuator.commandDataType
%   firmware -> MATLAB:
%       uint32 little-endian responseMagic
%       uint16 little-endian protocolVersion
%       uint16 little-endian sampleSizeBytes
%       uint32 little-endian resultSampleCount
%       uint32 little-endian endianMarker
%       uint32 little-endian schemaId
%       full packed payload block, resultSampleCount packets
%
% Notes:
%   - This is not plant agnostic. It is specifically for encoder velocity output.
%   - It does not assume that every command must produce motion. Stiction/no-motion
%     at low command is allowed. The script checks internal consistency of the
%     encoder/velocity estimator, not plant performance.

clear; clc;
addpath(fileparts(fileparts(mfilename("fullpath"))));

%% =========================
% USER CONFIG
% =========================
projectCfg = core.ProjectConfig.build_cfg();
cfg = struct();
cfg.version = "validate_encoder_velocity_estimator_v010_mt_method_audit_bulk_tcp";

% Shared target config comes from open_loop/config.json.
cfg.mcu = projectCfg.mcu;
cfg.mcu.timeoutMarginPercent = 10;
cfg.mcu.maxAcquisitionSamples = 1400;

% Required encoder config supplied by user.
cfg.encoder.countsPerMechanicalRev = 105.6;

% Acquisition/command config. Keep this aligned with the master script style.
cfg.source.mode = "tcp";
cfg.actuator.commandDataType = projectCfg.actuator.dataType;
cfg.actuator.commandLowerLimit = projectCfg.actuator.lowerLimit;
cfg.actuator.commandUpperLimit = projectCfg.actuator.upperLimit;
cfg.acquisition.sampleRateHz = projectCfg.mcu.sampleRateHz;
cfg.acquisition.expectedSampleTimeSeconds = 1 / cfg.acquisition.sampleRateHz;

% Default command levels used by the generated validation experiments.
% Adjust these if your driver/motor uses a narrower safe command envelope.
commandLowerLimit = double(cfg.actuator.commandLowerLimit);
commandUpperLimit = double(cfg.actuator.commandUpperLimit);
commandSpan = commandUpperLimit - commandLowerLimit;
cfg.command.inactive = commandLowerLimit;
cfg.command.low = commandLowerLimit + 0.20 * commandSpan;
cfg.command.mid = commandLowerLimit + 0.50 * commandSpan;
cfg.command.high = commandLowerLimit + 0.80 * commandSpan;
cfg.command.max = commandLowerLimit + 0.92 * commandSpan;

% The script generates multiple experiments automatically. No manual command
% vector is required. Leave this empty unless you want to append one custom
% experiment at the end.
cfg.command.customVector = [];

% Versioned bulk binary protocol. Firmware must match this exactly.
% Magic values are numeric constants, not text sent as printable characters.
cfg.tcp.byteOrder = "littleEndian";
cfg.tcp.protocolVersion = uint16(196);
cfg.tcp.requestMagic = uint32(hex2dec('53595136'));    % SYQ6
cfg.tcp.responseMagic = uint32(hex2dec('53595236'));   % SYR6
cfg.tcp.endianMarker = uint32(hex2dec('01020304'));
cfg.tcp.schemaId = uint32(hex2dec('56444231'));        % VDB1
cfg.tcp.responseHeaderBytes = 20;

% Packed binary response schema for one returned sample. Firmware must send
% fields in exactly this order with no C-struct padding.
cfg.tcp.packetFields = struct( ...
    'name', { ...
        'sampleIndex', 'timestampUs', 'commandEcho', 'encoderCount', ...
        'deltaCount', 'velocityRadPerSec', 'velocityMethod', ...
        'estimatorValid', 'dtUs'}, ...
    'type', { ...
        'uint32', 'uint64', 'single', 'int64', ...
        'int32', 'single', 'uint8', ...
        'uint8', 'uint32'});

% Optional sign convention. Use +1 normally. Use -1 if positive count change
% corresponds to negative firmware velocity.
cfg.encoder.velocitySign = +1;

% Firmware velocityMethod code map. Adjust these values if your firmware uses
% different numeric codes. The validator treats M/T behavior explicitly instead
% of merely checking for nonzero method values.
cfg.encoder.methodCode.invalid = 0;      % no valid velocity estimate / stopped
cfg.encoder.methodCode.mMethod = 1;      % M-method: counts per fixed sample time
cfg.encoder.methodCode.tMethod = 2;      % T-method: time between encoder count events
cfg.encoder.methodCode.hybridBlend = 3;  % blend between T-method and M-method
cfg.encoder.methodCode.heldLast = 4;     % held/aged estimate between count events
cfg.encoder.methodCode.zeroNoRecentEdge = 5;

% Firmware M/T classifier thresholds. These mirror Encoder.h.
cfg.encoder.periodOnlyMaxCount = 4;
cfg.encoder.countOnlyMinCount = 8;
cfg.encoder.countDominanceThreshold = 0.5;

% Validation policy. These are estimator-validation tolerances, not model-fit
% tolerances from the main pipeline.
cfg.policy.acceptanceMargin = 0.10;
cfg.policy.maxTimestampJitterFraction = 0.30;
cfg.policy.maxDtTimestampMismatchFraction = 0.30;
cfg.policy.maxCommandEchoError = 0.51;             % commandEcho is single, command is integer-like
cfg.policy.maxEstimatorInvalidFraction = 0.20;
cfg.policy.maxDeltaCountMismatchFraction = 0;
cfg.policy.maxSignMismatchFraction = 0.02;
cfg.policy.minReliableDeltaCounts = 2;
cfg.policy.minDynamicCountsForIntegralCheck = 20;
cfg.policy.maxIntegralRelativeError = 0.15;
cfg.policy.noMotionRunMinSamples = 8;
cfg.policy.noMotionVelocityQuantumMultiplier = 0.75;
cfg.policy.maxNoMotionNonzeroVelocityFraction = 0.02;
cfg.policy.maxLagSearchSamples = 30;
cfg.policy.maxAllowedEstimatorLagSeconds = 0.040;
cfg.policy.minLagCorrelationForHardFailure = 0.45;
cfg.policy.methodSwitchGuardSamples = 2;
cfg.policy.maxMethodSwitchJumpQuantumMultiplier = 8;
cfg.policy.enforceSampleWiseVelocityConsistency = false;
cfg.policy.maxSampleWiseVelocityRelativeErrorP95 = 0.40;
cfg.policy.maxUnknownVelocityMethodFraction = 0.00;
cfg.policy.minMethodSelectionSamples = 8;
cfg.policy.maxWrongVelocityMethodFraction = 0.10;
cfg.policy.minTMethodPulseEvents = 5;
cfg.policy.maxTMethodSignMismatchFraction = 0.02;
cfg.policy.integralWindowSeconds = 0.50;
cfg.policy.minDynamicCountsForWindowIntegralCheck = 8;
cfg.policy.maxWindowIntegralRelativeErrorP95 = 0.25;
cfg.policy.verbosePerExperiment = true;

% Coverage policy. These checks ensure that experiments intended to test
% motion actually produced enough encoder evidence. A protocol/estimator can
% be internally consistent while an experiment still fails to excite the
% intended region; v006 reports that separately instead of silently passing.
cfg.coverage.scoutLevels = [30 45 60 75 90 110 130 160 190 220];
cfg.coverage.scoutHoldSeconds = 0.40;
cfg.coverage.scoutRestSeconds = 0.15;
cfg.coverage.minScoutActiveCounts = 6;
cfg.coverage.minIdleAbsCounts = 0;
cfg.coverage.minDynamicAbsCounts = 40;
cfg.coverage.minLowDynamicAbsCounts = 10;
cfg.coverage.minMovingReliableSamples = 8;
cfg.coverage.minMovingValidVelocitySamples = 8;
cfg.coverage.minMovingVelocityMethodSamples = 8;
cfg.coverage.requireAdaptiveScout = true;

cfg.report.writeFiles = true;
cfg.report.outputPrefix = "encoder_velocity_v010_mt_validation";


%% =========================
% BUILD + RUN EXPERIMENTS
% =========================
fprintf('\n============================================================\n');
fprintf('ENCODER VELOCITY ESTIMATOR FULL VALIDATION\n');
fprintf('============================================================\n');
fprintf('version: %s\n', cfg.version);
fprintf('target:  %s:%d\n', char(core.Firmware.describe_mcu_endpoint(cfg.mcu)), cfg.mcu.port);
fprintf('counts per mechanical rev: %.12g\n', cfg.encoder.countsPerMechanicalRev);
fprintf('sample rate: %.6g Hz\n', cfg.acquisition.sampleRateHz);
thresholds = method_region_thresholds(cfg);
fprintf('M/T regions: T<=%.6g counts/sample (%.6g rad/s), hybrid %.6g..%.6g counts/sample, M>=%.6g counts/sample (%.6g rad/s)\n', ...
    thresholds.periodOnlyMaxCount, thresholds.periodOnlyMaxRadPerSec, ...
    thresholds.hybridMinCount, thresholds.hybridMaxCount, ...
    thresholds.countOnlyMinCount, thresholds.countOnlyMinRadPerSec);
fprintf('velocityMethod code map: invalid=%d, M=%d, T=%d, hybrid=%d, held=%d, zero=%d\n', ...
    cfg.encoder.methodCode.invalid, cfg.encoder.methodCode.mMethod, ...
    cfg.encoder.methodCode.tMethod, cfg.encoder.methodCode.hybridBlend, ...
    cfg.encoder.methodCode.heldLast, cfg.encoder.methodCode.zeroNoRecentEdge);
fprintf('max samples per acquisition: %d\n', cfg.mcu.maxAcquisitionSamples);

validate_config(cfg);
run_protocol_smoke_test(cfg);

allResults = empty_result_table();
allData = table();
experimentSummaries = table();
experiments = struct('name', {}, 'purpose', {}, 'commandVector', {}, 'metadata', {});

% First run only no-motion/scout experiments. The scout is used to choose
% command levels that actually produce encoder motion on this hardware.
initialExperiments = build_initial_encoder_velocity_experiments(cfg);
fprintf('\nInitial experiment plan\n');
print_experiment_plan(initialExperiments, cfg);
[allResults, allData, experimentSummaries] = run_experiment_batch(initialExperiments, cfg, allResults, allData, experimentSummaries, 1);
experiments = [experiments, initialExperiments];

scoutData = allData(strcmp(string(allData.experimentName), "activation_scout"), :);
scoutExperiment = initialExperiments(strcmp(string({initialExperiments.name}), "activation_scout"));
scoutSummary = analyze_activation_scout(scoutData, cfg, scoutExperiment);
print_activation_scout_summary(scoutSummary);

% Build the remaining tests from measured activation behavior. If the scout
% does not find usable motion, fail before pretending validation passed.
dynamicExperiments = build_adaptive_encoder_velocity_experiments(cfg, scoutSummary);
fprintf('\nAdaptive experiment plan\n');
print_experiment_plan(dynamicExperiments, cfg);
[allResults, allData, experimentSummaries] = run_experiment_batch(dynamicExperiments, cfg, allResults, allData, experimentSummaries, numel(initialExperiments) + 1);
experiments = [experiments, dynamicExperiments];

%% =========================
% FINAL REPORT
% =========================
fprintf('\n============================================================\n');
fprintf('FINAL ENCODER VELOCITY VALIDATION SUMMARY\n');
fprintf('============================================================\n');
print_final_summary(experimentSummaries, allResults);

if cfg.report.writeFiles
    write_full_validation_report(cfg, experimentSummaries, allResults, allData);
end

hardFailures = allResults(strcmp(allResults.severity, "hard") & strcmp(allResults.status, "FAIL"), :);
if height(hardFailures) > 0
    error('EncoderVelocityValidation:Failed', ...
        'Encoder velocity estimator validation failed: %d hard check(s) failed across %d experiment(s).', ...
        height(hardFailures), numel(unique(hardFailures.experimentName)));
end

fprintf('\nEncoder velocity estimator validation passed all hard and coverage checks.\n');

%% =========================
% LOCAL FUNCTIONS
% =========================

function omega = counts_per_sample_to_rad_per_sec(countsPerSample, cfg)
    nominalDt = 1 / cfg.acquisition.sampleRateHz;
    anglePerCount = 2*pi / cfg.encoder.countsPerMechanicalRev;
    omega = countsPerSample * anglePerCount / max(nominalDt, eps);
end

function thresholds = method_region_thresholds(cfg)
    thresholds = struct();
    thresholds.periodOnlyMaxCount = cfg.encoder.periodOnlyMaxCount;
    thresholds.countOnlyMinCount = cfg.encoder.countOnlyMinCount;
    thresholds.hybridMinCount = cfg.encoder.periodOnlyMaxCount + 1;
    thresholds.hybridMaxCount = cfg.encoder.countOnlyMinCount - 1;
    thresholds.periodOnlyMaxRadPerSec = counts_per_sample_to_rad_per_sec(thresholds.periodOnlyMaxCount, cfg);
    thresholds.countOnlyMinRadPerSec = counts_per_sample_to_rad_per_sec(thresholds.countOnlyMinCount, cfg);
end

function validate_velocity_method_code_config(cfg)
    required = ["invalid", "mMethod", "tMethod", "hybridBlend", "heldLast", "zeroNoRecentEdge"];
    if ~struct_has_member(cfg.encoder, "methodCode")
        error('EncoderVelocityValidation:MissingMethodCodeConfig', 'Missing cfg.encoder.methodCode.');
    end
    values = zeros(numel(required), 1);
    for i = 1:numel(required)
        f = required(i);
        if ~struct_has_member(cfg.encoder.methodCode, f)
            error('EncoderVelocityValidation:MissingMethodCodeConfig', 'Missing cfg.encoder.methodCode.%s.', f);
        end
        values(i) = double(cfg.encoder.methodCode.(f));
        if ~isfinite(values(i)) || values(i) < 0 || values(i) > 255 || round(values(i)) ~= values(i)
            error('EncoderVelocityValidation:InvalidMethodCodeConfig', 'cfg.encoder.methodCode.%s must be an integer in [0,255].', f);
        end
    end
    if numel(unique(values)) ~= numel(values)
        error('EncoderVelocityValidation:InvalidMethodCodeConfig', 'velocityMethod codes must be distinct.');
    end
end

function codes = velocity_method_known_codes(cfg)
    codes = [cfg.encoder.methodCode.invalid; cfg.encoder.methodCode.mMethod; ...
        cfg.encoder.methodCode.tMethod; cfg.encoder.methodCode.hybridBlend; ...
        cfg.encoder.methodCode.heldLast; cfg.encoder.methodCode.zeroNoRecentEdge];
    codes = double(codes(:));
end

function validate_config(cfg)
    requiredMcuFields = ["port", "timeoutSeconds", "timeoutMarginPercent", "maxAcquisitionSamples"];
    for i = 1:numel(requiredMcuFields)
        f = requiredMcuFields(i);
        if ~struct_has_member(cfg.mcu, f)
            error('EncoderVelocityValidation:MissingConfig', 'Missing cfg.mcu.%s.', f);
        end
    end

    if isempty(mcu_endpoint_candidates(cfg.mcu))
        error('EncoderVelocityValidation:MissingEndpoint', ...
            'cfg.mcu must define mcu.host, mcu.hostname, or mcu.ip.');
    end
    if ~isfinite(double(cfg.mcu.port)) || double(cfg.mcu.port) <= 0
        error('EncoderVelocityValidation:InvalidPort', 'cfg.mcu.port must be a positive port number.');
    end
    if ~isfinite(double(cfg.mcu.timeoutSeconds)) || double(cfg.mcu.timeoutSeconds) <= 0
        error('EncoderVelocityValidation:InvalidTimeout', 'cfg.mcu.timeoutSeconds must be positive.');
    end
    if ~isfinite(double(cfg.mcu.maxAcquisitionSamples)) || double(cfg.mcu.maxAcquisitionSamples) <= 0
        error('EncoderVelocityValidation:InvalidMaxSamples', 'cfg.mcu.maxAcquisitionSamples must be positive.');
    end
    if ~isfinite(cfg.encoder.countsPerMechanicalRev) || cfg.encoder.countsPerMechanicalRev <= 0
        error('EncoderVelocityValidation:InvalidCountsPerRev', ...
            'cfg.encoder.countsPerMechanicalRev must be a positive finite value.');
    end
    if ~ismember(cfg.encoder.velocitySign, [-1, 1])
        error('EncoderVelocityValidation:InvalidVelocitySign', 'cfg.encoder.velocitySign must be +1 or -1.');
    end
    validate_velocity_method_code_config(cfg);
    if ~isfinite(cfg.acquisition.sampleRateHz) || cfg.acquisition.sampleRateHz <= 0
        error('EncoderVelocityValidation:InvalidSampleRate', 'cfg.acquisition.sampleRateHz must be positive.');
    end
    if ~isfinite(double(cfg.actuator.commandLowerLimit)) || ...
            ~isfinite(double(cfg.actuator.commandUpperLimit)) || ...
            double(cfg.actuator.commandUpperLimit) <= double(cfg.actuator.commandLowerLimit)
        error('EncoderVelocityValidation:InvalidCommandLimits', ...
            'Command upper limit must be finite and greater than the lower limit.');
    end
    validate_command_datatype(cfg.actuator.commandDataType);
    if ~host_is_little_endian()
        error('EncoderVelocityValidation:HostEndianUnsupported', ...
            'This script currently assumes a little-endian MATLAB host for typecast-based serialization.');
    end
end

function tf = host_is_little_endian()
    bytes = typecast(uint16(1), 'uint8');
    tf = bytes(1) == 1;
end

function tf = struct_has_member(value, fieldName)
    if ~isstruct(value)
        tf = false;
        return;
    end

    tf = any(strcmp(fieldnames(value), char(fieldName)));
end

function endpoints = mcu_endpoint_candidates(mcu)
    endpoints = strings(0, 1);

    if struct_has_member(mcu, "host")
        endpoints = append_nonempty_unique_endpoint(endpoints, mcu.host);
    end

    if struct_has_member(mcu, "hostname")
        endpoints = append_nonempty_unique_endpoint(endpoints, mcu.hostname);
    end

    if struct_has_member(mcu, "ip")
        endpoints = append_nonempty_unique_endpoint(endpoints, mcu.ip);
    end
end

function endpoints = append_nonempty_unique_endpoint(endpoints, value)
    endpoint = strtrim(string(value));

    if strlength(endpoint) == 0 || any(endpoint == endpoints)
        return
    end

    endpoints(end + 1, 1) = endpoint;
end

function client = open_mcu_tcp_client(mcu, timeoutSeconds)
    endpoints = mcu_endpoint_candidates(mcu);
    port = double(mcu.port);
    lastConnectionError = [];

    for endpointIndex = 1:numel(endpoints)
        endpoint = endpoints(endpointIndex);

        try
            client = tcpclient( ...
                char(endpoint), ...
                port, ...
                'Timeout', ...
                timeoutSeconds);

            if endpointIndex > 1
                fprintf('  connected to MCU endpoint fallback %s:%d\n', endpoint, port);
            end

            return
        catch connectionError
            lastConnectionError = connectionError;

            if endpointIndex < numel(endpoints)
                fprintf('  MCU endpoint %s:%d unavailable; trying fallback.\n', endpoint, port);
            end
        end
    end

    error('EncoderVelocityValidation:McuConnectionFailed', ...
        'Could not connect to MCU endpoint(s) %s:%d. Last error: %s', ...
        strjoin(endpoints, ' -> '), ...
        port, ...
        lastConnectionError.message);
end

function experiments = build_initial_encoder_velocity_experiments(cfg)
    fs = cfg.acquisition.sampleRateHz;
    u0 = cfg.command.inactive;

    experiments = struct('name', {}, 'purpose', {}, 'commandVector', {}, 'metadata', {});

    experiments(end+1) = make_experiment( ...
        "idle_baseline", ...
        "stationary no-command baseline; catches nonzero/stale velocity with no encoder motion", ...
        hold_command(u0, seconds_to_samples(3.0, fs), cfg), ...
        struct('coverageMode', "idle"));

    [scoutVector, scoutMetadata] = build_activation_scout_command(cfg);
    experiments(end+1) = make_experiment( ...
        "activation_scout", ...
        "measured command-response scout; discovers low/mid/high motion commands for later tests", ...
        scoutVector, scoutMetadata);

    validate_experiment_lengths(experiments, cfg);
end

function experiments = build_adaptive_encoder_velocity_experiments(cfg, scoutSummary)
    fs = cfg.acquisition.sampleRateHz;
    u0 = cfg.command.inactive;
    uLow = scoutSummary.lowCommand;
    uMid = scoutSummary.midCommand;
    uHigh = scoutSummary.highCommand;
    uMax = scoutSummary.maxCommand;

    if ~isfinite(uLow) || ~isfinite(uMid) || ~isfinite(uHigh)
        error('EncoderVelocityValidation:ScoutNoActiveCommand', ...
            'Activation scout found no usable motion. Cannot build adaptive velocity validation experiments.');
    end

    experiments = struct('name', {}, 'purpose', {}, 'commandVector', {}, 'metadata', {});

    experiments(end+1) = make_experiment( ...
        "slow_ramp_up_down", ...
        "smooth count accumulation, timestamp/dt consistency, sign consistency, lag estimate", ...
        [hold_command(u0, seconds_to_samples(0.75, fs), cfg); ...
         ramp_command(u0, uHigh, seconds_to_samples(2.0, fs), cfg); ...
         hold_command(uHigh, seconds_to_samples(0.75, fs), cfg); ...
         ramp_command(uHigh, u0, seconds_to_samples(2.0, fs), cfg); ...
         hold_command(u0, seconds_to_samples(0.75, fs), cfg)], ...
         struct('coverageMode', "dynamic"));

    stepLevels = unique(round([u0, uLow, uMid, uHigh, uMax, u0]), 'stable');
    experiments(end+1) = make_experiment( ...
        "multi_level_holds", ...
        "constant-command holds across discovered low/mid/high levels; checks estimator stability and integral consistency", ...
        concat_holds(stepLevels, seconds_to_samples(0.85, fs), cfg), ...
        struct('coverageMode', "dynamic"));

    experiments(end+1) = make_experiment( ...
        "short_pulses", ...
        "start/stop transients; checks estimator valid flag, sign, lag, and no-motion handling", ...
        build_pulse_train([uLow, uMid, uHigh, uMax], u0, seconds_to_samples(0.22, fs), seconds_to_samples(0.45, fs), cfg), ...
        struct('coverageMode', "dynamic"));

    lowStart = max(u0, uLow - max(5, round(0.30 * max(1, uLow - u0))));
    lowStop = min(uMid, uLow + max(20, round(0.50 * max(1, uMid - uLow))));
    lowLevels = unique(round([u0, linspace(lowStart, lowStop, 8), u0]), 'stable');
    experiments(end+1) = make_experiment( ...
        "low_speed_staircase", ...
        "low-count/near-threshold region around measured active command; validates estimator behavior with actual low-speed motion", ...
        concat_holds(lowLevels, seconds_to_samples(0.65, fs), cfg), ...
        struct('coverageMode', "low_dynamic"));

    experiments(end+1) = make_experiment( ...
        "near_low_speed_prbs", ...
        "small low-speed toggles around measured active command; stresses estimator method changes and count quantization behavior", ...
        build_near_low_speed_prbs(cfg, seconds_to_samples(7.5, fs), uLow, uMid), ...
        struct('coverageMode', "low_dynamic"));

    experiments(end+1) = make_experiment( ...
        "coast_down", ...
        "run then inactive command; validates no-motion transition and velocity decay consistency", ...
        [hold_command(u0, seconds_to_samples(0.75, fs), cfg); ...
         hold_command(uHigh, seconds_to_samples(1.75, fs), cfg); ...
         hold_command(u0, seconds_to_samples(4.0, fs), cfg)], ...
         struct('coverageMode', "dynamic"));

    if ~isempty(cfg.command.customVector)
        experiments(end+1) = make_experiment( ...
            "custom_user_vector", ...
            "user-provided custom command vector appended to generated validation suite", ...
            cast_command_vector(cfg.command.customVector(:), cfg), ...
            struct('coverageMode', "diagnostic"));
    end

    validate_experiment_lengths(experiments, cfg);
end

function [v, metadata] = build_activation_scout_command(cfg)
    fs = cfg.acquisition.sampleRateHz;
    u0 = cfg.command.inactive;
    restSamples = seconds_to_samples(cfg.coverage.scoutRestSeconds, fs);
    holdSamples = seconds_to_samples(cfg.coverage.scoutHoldSeconds, fs);
    levels = unique(round(cfg.coverage.scoutLevels(:).'), 'stable');
    levels = levels(levels >= cfg.actuator.commandLowerLimit & levels <= cfg.actuator.commandUpperLimit);
    if isempty(levels)
        error('EncoderVelocityValidation:EmptyScoutLevels', 'cfg.coverage.scoutLevels produced no valid command levels.');
    end

    raw = hold_command(u0, restSamples, cfg);
    segmentStart = [];
    segmentEnd = [];
    segmentLevel = [];
    for i = 1:numel(levels)
        raw = [raw; hold_command(u0, restSamples, cfg)]; %#ok<AGROW>
        startIdx = numel(raw) + 1;
        raw = [raw; hold_command(levels(i), holdSamples, cfg)]; %#ok<AGROW>
        endIdx = numel(raw);
        segmentStart(end+1,1) = startIdx; %#ok<AGROW>
        segmentEnd(end+1,1) = endIdx; %#ok<AGROW>
        segmentLevel(end+1,1) = levels(i); %#ok<AGROW>
    end
    raw = [raw; hold_command(u0, restSamples, cfg)];

    v = cast_command_vector(raw, cfg);
    metadata = struct();
    metadata.coverageMode = "scout";
    metadata.scoutLevels = segmentLevel;
    metadata.scoutStart = segmentStart;
    metadata.scoutEnd = segmentEnd;
    metadata.scoutHoldSamples = holdSamples;
end

function validate_experiment_lengths(experiments, cfg)
    for k = 1:numel(experiments)
        n = numel(experiments(k).commandVector);
        if n <= 0
            error('EncoderVelocityValidation:EmptyExperiment', 'Experiment %s has no samples.', experiments(k).name);
        end
        if n > cfg.mcu.maxAcquisitionSamples
            error('EncoderVelocityValidation:ExperimentTooLong', ...
                'Experiment %s has %d samples, exceeding cfg.mcu.maxAcquisitionSamples=%d.', ...
                experiments(k).name, n, cfg.mcu.maxAcquisitionSamples);
        end
    end
end

function experiment = make_experiment(name, purpose, commandVector, metadata)
    if isempty(metadata)
        metadata = struct('coverageMode', "diagnostic");
    end
    if ~struct_has_member(metadata, "coverageMode")
        metadata.coverageMode = "diagnostic";
    end
    experiment = struct();
    experiment.name = string(name);
    experiment.purpose = string(purpose);
    experiment.commandVector = commandVector(:);
    experiment.metadata = metadata;
end

function n = seconds_to_samples(seconds, sampleRateHz)
    n = max(1, round(seconds * sampleRateHz));
end

function v = hold_command(command, n, cfg)
    v = cast_command_vector(repmat(command, n, 1), cfg);
end

function v = ramp_command(commandStart, commandEnd, n, cfg)
    v = cast_command_vector(round(linspace(commandStart, commandEnd, n)).', cfg);
end

function v = concat_holds(levels, holdSamples, cfg)
    v = [];
    for i = 1:numel(levels)
        v = [v; hold_command(levels(i), holdSamples, cfg)]; %#ok<AGROW>
    end
end

function v = build_pulse_train(levels, inactive, pulseSamples, restSamples, cfg)
    v = hold_command(inactive, restSamples, cfg);
    for i = 1:numel(levels)
        v = [v; hold_command(levels(i), pulseSamples, cfg); hold_command(inactive, restSamples, cfg)]; %#ok<AGROW>
        v = [v; hold_command(levels(i), pulseSamples, cfg); hold_command(inactive, restSamples, cfg)]; %#ok<AGROW>
    end
end

function v = build_near_low_speed_prbs(cfg, n, lowCommand, midCommand)
    rng(11, 'twister');
    u0 = cfg.command.inactive;
    if ~isfinite(lowCommand)
        lowCommand = cfg.command.low;
    end
    if ~isfinite(midCommand)
        midCommand = cfg.command.mid;
    end
    span = max(4, round(0.35 * max(1, midCommand - lowCommand)));
    values = unique(round([max(u0, lowCommand - span), lowCommand, min(midCommand, lowCommand + span), midCommand, u0]), 'stable');
    segmentMin = seconds_to_samples(0.08, cfg.acquisition.sampleRateHz);
    segmentMax = seconds_to_samples(0.28, cfg.acquisition.sampleRateHz);
    raw = [];
    while numel(raw) < n
        level = values(randi(numel(values)));
        runLength = randi([segmentMin, segmentMax]);
        raw = [raw; repmat(level, runLength, 1)]; %#ok<AGROW>
    end
    raw = raw(1:n);
    raw(1:seconds_to_samples(0.5, cfg.acquisition.sampleRateHz)) = u0;
    raw(end-seconds_to_samples(0.5, cfg.acquisition.sampleRateHz)+1:end) = u0;
    v = cast_command_vector(raw, cfg);
end

function v = cast_command_vector(x, cfg)
    x = double(x(:));
    x = min(max(x, cfg.actuator.commandLowerLimit), cfg.actuator.commandUpperLimit);
    switch lower(string(cfg.actuator.commandDataType))
        case "uint8"
            v = uint8(round(x));
        case "uint16"
            v = uint16(round(x));
        case {"single", "float", "float32"}
            v = single(x);
        case "double"
            v = double(x);
        otherwise
            error('EncoderVelocityValidation:UnsupportedCommandType', ...
                'Unsupported cfg.actuator.commandDataType: %s.', cfg.actuator.commandDataType);
    end
end

function validate_command_datatype(commandDataType)
    ok = ismember(lower(string(commandDataType)), ["uint8", "uint16", "single", "float", "float32", "double"]);
    if ~ok
        error('EncoderVelocityValidation:UnsupportedCommandType', ...
            'Unsupported command data type: %s.', commandDataType);
    end
end

function print_experiment_plan(experiments, cfg)
    fprintf('\nExperiment plan\n');
    fprintf('  idx | samples | duration s | name\n');
    fprintf('  ----+---------+------------+-----------------------------\n');
    for k = 1:numel(experiments)
        n = numel(experiments(k).commandVector);
        fprintf('  %3d | %7d | %10.3f | %s\n', k, n, n / cfg.acquisition.sampleRateHz, experiments(k).name);
    end
end

function [allResults, allData, experimentSummaries] = run_experiment_batch(experiments, cfg, allResults, allData, experimentSummaries, startIndex)
    for localIndex = 1:numel(experiments)
        experimentIndex = startIndex + localIndex - 1;
        experiment = experiments(localIndex);
        fprintf('\n------------------------------------------------------------\n');
        fprintf('Experiment %d | %s\n', experimentIndex, experiment.name);
        fprintf('  purpose: %s\n', experiment.purpose);
        fprintf('  samples: %d\n', numel(experiment.commandVector));

        T = acquire_encoder_velocity_table_tcp(cfg, experiment);
        T.experimentIndex = repmat(experimentIndex, height(T), 1);
        T.experimentName = repmat(string(experiment.name), height(T), 1);
        T.commandRequested = double(experiment.commandVector(:));

        [experimentResults, prepared] = validate_one_experiment(T, cfg, experiment);
        allResults = [allResults; experimentResults]; %#ok<AGROW>
        allData = [allData; T]; %#ok<AGROW>

        thisSummary = summarize_experiment_results(experimentResults, experiment, prepared);
        experimentSummaries = [experimentSummaries; thisSummary]; %#ok<AGROW>

        if cfg.policy.verbosePerExperiment
            print_experiment_summary(thisSummary);
        end
    end
end

function scoutSummary = analyze_activation_scout(T, cfg, experiment)
    if isempty(T) || height(T) == 0
        error('EncoderVelocityValidation:EmptyScoutData', 'Activation scout returned no samples.');
    end
    metadata = experiment.metadata;
    if ~struct_has_member(metadata, "scoutLevels") || ...
            ~struct_has_member(metadata, "scoutStart") || ...
            ~struct_has_member(metadata, "scoutEnd")
        error('EncoderVelocityValidation:MissingScoutMetadata', 'Activation scout experiment is missing segment metadata.');
    end

    levels = double(metadata.scoutLevels(:));
    absTravel = nan(numel(levels), 1);
    netTravel = nan(numel(levels), 1);
    validFrac = nan(numel(levels), 1);
    movingSamples = nan(numel(levels), 1);

    encoderCount = double(T.encoderCount(:));
    deltaCount = double(T.deltaCount(:));
    estimatorValid = double(T.estimatorValid(:)) ~= 0;
    for i = 1:numel(levels)
        idx = metadata.scoutStart(i):metadata.scoutEnd(i);
        idx = idx(idx >= 1 & idx <= height(T));
        if numel(idx) < 2
            continue;
        end
        absTravel(i) = sum(abs(deltaCount(idx)), 'omitnan');
        netTravel(i) = encoderCount(idx(end)) - encoderCount(idx(1));
        validFrac(i) = mean(estimatorValid(idx));
        movingSamples(i) = nnz(abs(deltaCount(idx)) > 0);
    end

    active = absTravel >= cfg.coverage.minScoutActiveCounts & movingSamples >= 2;
    if cfg.coverage.requireAdaptiveScout && ~any(active)
        error('EncoderVelocityValidation:ScoutNoActiveCommand', ...
            'Activation scout did not find any command with at least %d counts of motion.', cfg.coverage.minScoutActiveCounts);
    end

    activeLevels = levels(active);
    if isempty(activeLevels)
        lowCommand = NaN; midCommand = NaN; highCommand = NaN; maxCommand = NaN;
    else
        lowCommand = activeLevels(1);
        midCommand = activeLevels(max(1, ceil(numel(activeLevels) / 2)));
        highCommand = activeLevels(end);
        maxCommand = activeLevels(end);
    end

    scoutSummary = struct();
    scoutSummary.levels = levels;
    scoutSummary.absTravel = absTravel;
    scoutSummary.netTravel = netTravel;
    scoutSummary.validFrac = validFrac;
    scoutSummary.movingSamples = movingSamples;
    scoutSummary.active = active;
    scoutSummary.lowCommand = lowCommand;
    scoutSummary.midCommand = midCommand;
    scoutSummary.highCommand = highCommand;
    scoutSummary.maxCommand = maxCommand;
end

function print_activation_scout_summary(scoutSummary)
    fprintf('\nActivation scout summary\n');
    fprintf('  level | abs counts | net counts | moving samples | valid frac | active\n');
    fprintf('  ------+------------+------------+----------------+------------+--------\n');
    for i = 1:numel(scoutSummary.levels)
        fprintf('  %5.0f | %10.0f | %10.0f | %14.0f | %10.3f | %s\n', ...
            scoutSummary.levels(i), scoutSummary.absTravel(i), scoutSummary.netTravel(i), ...
            scoutSummary.movingSamples(i), scoutSummary.validFrac(i), string_pass_fail(scoutSummary.active(i)));
    end
    fprintf('  selected low/mid/high commands: %.0f / %.0f / %.0f\n', ...
        scoutSummary.lowCommand, scoutSummary.midCommand, scoutSummary.highCommand);
end

function T = acquire_encoder_velocity_table_tcp(cfg, experiment)
    commandVector = experiment.commandVector(:);
    n = numel(commandVector);
    if n > cfg.mcu.maxAcquisitionSamples
        error('EncoderVelocityValidation:TooManySamples', ...
            'Experiment %s exceeds max acquisition samples.', experiment.name);
    end

    packetBytes = packed_packet_num_bytes(cfg.tcp.packetFields);
    timeoutSeconds = transaction_timeout_seconds(n, cfg);

    fprintf('  TCP transaction timeout: %.3f s\n', timeoutSeconds);

    client = open_mcu_tcp_client(cfg.mcu, timeoutSeconds);
    cleanupClient = onCleanup(@() clear('client'));

    write_v196_request_header(client, cfg, n);
    write_command_vector(client, commandVector, cfg.actuator.commandDataType);

    responseHeaderBytes = read_exact_tcp_bytes(client, cfg.tcp.responseHeaderBytes, timeoutSeconds, 'v196 response header');
    header = decode_v196_response_header(responseHeaderBytes, cfg, packetBytes, n, experiment.name);

    payloadBytes = read_exact_tcp_bytes(client, header.sampleCount * packetBytes, timeoutSeconds, 'encoder velocity payload');
    T = decode_packed_encoder_velocity_payload(payloadBytes, cfg.tcp.packetFields, header.sampleCount);
end

function run_protocol_smoke_test(cfg)
    fprintf('\nProtocol smoke test\n');
    smoke = make_experiment( ...
        "protocol_smoke_test", ...
        "tiny v196 protocol sanity check before full validation experiments", ...
        cast_command_vector([cfg.command.inactive; cfg.command.inactive; cfg.command.low; cfg.command.low; cfg.command.inactive], cfg), ...
        struct('coverageMode', "diagnostic"));
    try
        T = acquire_encoder_velocity_table_tcp(cfg, smoke);
    catch ME
        fprintf('  ❌ FAIL | v196 protocol smoke test did not complete.\n');
        fprintf('  reason: %s\n', ME.message);
        rethrow(ME);
    end

    fprintf('  returned rows: %d\n', height(T));
    nPreview = min(5, height(T));
    fprintf('  first decoded rows:\n');
    disp(T(1:nPreview, :));

    if height(T) ~= 5
        error('EncoderVelocityValidation:SmokeCountMismatch', ...
            'Protocol smoke test returned %d rows, expected 5.', height(T));
    end
    if any(diff(T.sampleIndex(:)) ~= 1)
        error('EncoderVelocityValidation:SmokeSampleIndex', ...
            'Protocol smoke test decoded non-consecutive sampleIndex values. Check packet layout.');
    end
    if any(diff(T.timestampUs(:)) <= 0)
        error('EncoderVelocityValidation:SmokeTimestamp', ...
            'Protocol smoke test decoded non-increasing timestampUs values. Check packet layout/endian.');
    end
    if any(~isfinite(T.commandEcho(:)))
        error('EncoderVelocityValidation:SmokeCommandEcho', ...
            'Protocol smoke test decoded non-finite commandEcho values. Check packet layout.');
    end
    fprintf('  ✅ PASS | v196 header + packet decode smoke test passed.\n');
end

function write_v196_request_header(client, cfg, sampleCount)
    commandSampleBytes = command_sample_num_bytes(cfg.actuator.commandDataType);
    write_uint32_le(client, cfg.tcp.requestMagic);
    write_uint16_le(client, cfg.tcp.protocolVersion);
    write_uint16_le(client, uint16(commandSampleBytes));
    write_uint32_le(client, uint32(sampleCount));
    write_uint32_le(client, cfg.tcp.endianMarker);
    write_uint32_le(client, cfg.tcp.schemaId);
end

function header = decode_v196_response_header(headerBytes, cfg, expectedPacketBytes, expectedSampleCount, experimentName)
    headerBytes = uint8(headerBytes(:).');
    if numel(headerBytes) ~= 20
        error('EncoderVelocityValidation:BadResponseHeaderSize', ...
            'Experiment %s: response header has %d bytes, expected 20.', experimentName, numel(headerBytes));
    end

    header = struct();
    header.magic = decode_uint32_le(headerBytes(1:4));
    header.protocolVersion = decode_uint16_le(headerBytes(5:6));
    header.sampleSizeBytes = decode_uint16_le(headerBytes(7:8));
    header.sampleCount = double(decode_uint32_le(headerBytes(9:12)));
    header.endianMarker = decode_uint32_le(headerBytes(13:16));
    header.schemaId = decode_uint32_le(headerBytes(17:20));

    if header.magic ~= cfg.tcp.responseMagic
        error('EncoderVelocityValidation:BadResponseMagic', ...
            ['Experiment %s: bad response magic 0x%08X, expected 0x%08X. ' ...
             'Firmware is likely using a different bulk protocol, sending text on TCP, or byte order is wrong.'], ...
            experimentName, header.magic, cfg.tcp.responseMagic);
    end
    if header.protocolVersion ~= cfg.tcp.protocolVersion
        error('EncoderVelocityValidation:BadProtocolVersion', ...
            'Experiment %s: firmware protocol version %d, expected %d.', ...
            experimentName, header.protocolVersion, cfg.tcp.protocolVersion);
    end
    if header.sampleSizeBytes ~= expectedPacketBytes
        error('EncoderVelocityValidation:BadSampleSize', ...
            ['Experiment %s: firmware sampleSizeBytes=%d, MATLAB expects %d. ' ...
             'If firmware sends a C struct, this is probably padding/alignment. Pack the struct or manually serialize fields.'], ...
            experimentName, header.sampleSizeBytes, expectedPacketBytes);
    end
    if header.sampleCount ~= expectedSampleCount
        error('EncoderVelocityValidation:ResultCountMismatch', ...
            'Experiment %s: firmware returned %d samples, expected %d.', ...
            experimentName, header.sampleCount, expectedSampleCount);
    end
    if header.endianMarker ~= cfg.tcp.endianMarker
        error('EncoderVelocityValidation:BadEndianMarker', ...
            'Experiment %s: bad endian marker 0x%08X, expected 0x%08X.', ...
            experimentName, header.endianMarker, cfg.tcp.endianMarker);
    end
    if header.schemaId ~= cfg.tcp.schemaId
        error('EncoderVelocityValidation:BadSchemaId', ...
            ['Experiment %s: firmware schema id 0x%08X, expected 0x%08X. ' ...
             'Use VDB1 velocity-debug firmware output for this validator.'], ...
            experimentName, header.schemaId, cfg.tcp.schemaId);
    end
end

function timeoutSeconds = transaction_timeout_seconds(sampleCount, cfg)
    nominalSeconds = sampleCount / cfg.acquisition.sampleRateHz;
    marginMultiplier = 1 + double(cfg.mcu.timeoutMarginPercent) / 100;
    timeoutSeconds = max(double(cfg.mcu.timeoutSeconds), nominalSeconds * marginMultiplier + 2.0);
end

function write_uint32_le(client, value)
    bytes = typecast(uint32(value), 'uint8');
    write(client, bytes, 'uint8');
end

function write_uint16_le(client, value)
    bytes = typecast(uint16(value), 'uint8');
    write(client, bytes, 'uint8');
end

function value = decode_uint32_le(bytes)
    bytes = uint8(bytes(:).');
    if numel(bytes) ~= 4
        error('EncoderVelocityValidation:BadUint32', 'Expected 4 bytes for uint32 decode.');
    end
    value = typecast(bytes, 'uint32');
end

function value = decode_uint16_le(bytes)
    bytes = uint8(bytes(:).');
    if numel(bytes) ~= 2
        error('EncoderVelocityValidation:BadUint16', 'Expected 2 bytes for uint16 decode.');
    end
    value = typecast(bytes, 'uint16');
end

function n = command_sample_num_bytes(commandDataType)
    switch lower(string(commandDataType))
        case "uint8"
            n = 1;
        case "uint16"
            n = 2;
        case {"single", "float", "float32"}
            n = 4;
        case "double"
            n = 8;
        otherwise
            error('EncoderVelocityValidation:UnsupportedCommandType', ...
                'Unsupported command data type: %s.', commandDataType);
    end
end

function write_command_vector(client, commandVector, commandDataType)
    commandDataType = lower(string(commandDataType));
    switch commandDataType
        case "uint8"
            write(client, uint8(commandVector(:)), 'uint8');
        case "uint16"
            bytes = typecast(uint16(commandVector(:)).', 'uint8');
            write(client, bytes, 'uint8');
        case {"single", "float", "float32"}
            bytes = typecast(single(commandVector(:)).', 'uint8');
            write(client, bytes, 'uint8');
        case "double"
            bytes = typecast(double(commandVector(:)).', 'uint8');
            write(client, bytes, 'uint8');
        otherwise
            error('EncoderVelocityValidation:UnsupportedCommandType', 'Unsupported command data type.');
    end
end

function bytes = read_exact_tcp_bytes(client, byteCount, timeoutSeconds, label)
    bytes = zeros(1, byteCount, 'uint8');
    have = 0;
    tStart = tic;
    while have < byteCount
        if toc(tStart) > timeoutSeconds
            error('EncoderVelocityValidation:TcpTimeout', ...
                'Timed out while reading %s: got %d/%d bytes.', label, have, byteCount);
        end
        available = client.NumBytesAvailable;
        if available <= 0
            pause(0.002);
            continue;
        end
        nRead = min(available, byteCount - have);
        chunk = read(client, nRead, 'uint8');
        bytes(have + (1:nRead)) = uint8(chunk(:)).';
        have = have + nRead;
    end
end

function packetBytes = packed_packet_num_bytes(packetFields)
    packetBytes = 0;
    for i = 1:numel(packetFields)
        packetBytes = packetBytes + primitive_type_num_bytes(packetFields(i).type);
    end
end

function n = primitive_type_num_bytes(typeName)
    switch lower(string(typeName))
        case {"uint8", "int8", "logical"}
            n = 1;
        case {"uint16", "int16"}
            n = 2;
        case {"uint32", "int32", "single", "float", "float32"}
            n = 4;
        case {"uint64", "int64", "double"}
            n = 8;
        otherwise
            error('EncoderVelocityValidation:UnsupportedPacketType', 'Unsupported packet type: %s.', typeName);
    end
end

function T = decode_packed_encoder_velocity_payload(payloadBytes, packetFields, sampleCount)
    payloadBytes = uint8(payloadBytes(:));
    packetBytes = packed_packet_num_bytes(packetFields);
    expectedBytes = packetBytes * sampleCount;
    if numel(payloadBytes) ~= expectedBytes
        error('EncoderVelocityValidation:BadPayloadSize', ...
            'Payload has %d bytes, expected %d.', numel(payloadBytes), expectedBytes);
    end

    values = struct();
    for i = 1:numel(packetFields)
        values.(packetFields(i).name) = zeros(sampleCount, 1);
    end

    offset = 1;
    for sampleIndex = 1:sampleCount
        for fieldIndex = 1:numel(packetFields)
            field = packetFields(fieldIndex);
            nBytes = primitive_type_num_bytes(field.type);
            fieldBytes = payloadBytes(offset:(offset + nBytes - 1));
            values.(field.name)(sampleIndex, 1) = decode_primitive_le(fieldBytes, field.type);
            offset = offset + nBytes;
        end
    end

    T = struct2table(values);
end

function value = decode_primitive_le(fieldBytes, typeName)
    fieldBytes = uint8(fieldBytes(:).');
    switch lower(string(typeName))
        case "uint8"
            value = double(typecast(fieldBytes, 'uint8'));
        case "int8"
            value = double(typecast(fieldBytes, 'int8'));
        case "uint16"
            value = double(typecast(fieldBytes, 'uint16'));
        case "int16"
            value = double(typecast(fieldBytes, 'int16'));
        case "uint32"
            value = double(typecast(fieldBytes, 'uint32'));
        case "int32"
            value = double(typecast(fieldBytes, 'int32'));
        case "uint64"
            value = double(typecast(fieldBytes, 'uint64'));
        case "int64"
            value = double(typecast(fieldBytes, 'int64'));
        case {"single", "float", "float32"}
            value = double(typecast(fieldBytes, 'single'));
        case "double"
            value = double(typecast(fieldBytes, 'double'));
        otherwise
            error('EncoderVelocityValidation:UnsupportedPacketType', 'Unsupported packet type: %s.', typeName);
    end
end

function [results, data] = validate_one_experiment(T, cfg, experiment)
    results = empty_result_table();
    data = prepare_data(T, cfg);
    results = validate_schema(data, cfg, experiment, results);
    results = validate_timing(data, cfg, experiment, results);
    results = validate_command_echo(data, cfg, experiment, results);
    results = validate_count_integrity(data, cfg, experiment, results);
    results = validate_estimator_validity(data, cfg, experiment, results);
    velocity = compute_count_derived_velocity(data, cfg);
    results = validate_velocity_finiteness(data, cfg, experiment, results);
    results = validate_velocity_method_codes(data, cfg, experiment, results);
    results = validate_mt_method_selection(data, velocity, cfg, experiment, results);
    results = validate_t_method_pulse_timing(data, velocity, cfg, experiment, results);
    results = validate_velocity_samplewise(data, velocity, cfg, experiment, results);
    results = validate_integral_consistency(data, velocity, cfg, experiment, results);
    results = validate_velocity_sign(data, velocity, cfg, experiment, results);
    results = validate_no_motion_behavior(data, velocity, cfg, experiment, results);
    results = validate_method_switching(data, velocity, cfg, experiment, results);
    results = estimate_estimator_lag(data, velocity, cfg, experiment, results);
    results = validate_experiment_coverage(data, velocity, cfg, experiment, results);
end

function data = prepare_data(T, cfg)
    required = ["sampleIndex", "timestampUs", "commandEcho", "encoderCount", "deltaCount", ...
        "velocityRadPerSec", "velocityMethod", "estimatorValid", "dtUs", "commandRequested"];
    for i = 1:numel(required)
        if ~ismember(required(i), string(T.Properties.VariableNames))
            error('EncoderVelocityValidation:MissingColumn', 'Missing required column: %s.', required(i));
        end
    end

    data = struct();
    data.T = T;
    data.n = height(T);
    data.sampleIndex = double(T.sampleIndex(:));
    data.timestampUs = double(T.timestampUs(:));
    data.commandEcho = double(T.commandEcho(:));
    data.commandRequested = double(T.commandRequested(:));
    data.encoderCount = double(T.encoderCount(:));
    data.deltaCount = double(T.deltaCount(:));
    data.velocity = double(T.velocityRadPerSec(:));
    data.velocityMethod = double(T.velocityMethod(:));
    data.estimatorValid = double(T.estimatorValid(:)) ~= 0;
    data.dtUs = double(T.dtUs(:));
    data.dtSeconds = data.dtUs * 1e-6;
    data.timestampDtSeconds = [NaN; diff(data.timestampUs) * 1e-6];
    data.anglePerCount = 2*pi / cfg.encoder.countsPerMechanicalRev;
    data.commandActive = abs(data.commandRequested - cfg.command.inactive) > 0;
end

function results = validate_schema(data, cfg, experiment, results)
    finiteAll = all(isfinite([data.sampleIndex; data.timestampUs; data.commandEcho; data.encoderCount; ...
        data.deltaCount; data.velocity; data.velocityMethod; data.dtUs]));
    results = add_result(results, experiment, "schema_finite", "hard", finiteAll, double(finiteAll), 1, ...
        "all numeric firmware fields must be finite");

    sampleCountOk = data.n > 0 && data.n <= cfg.mcu.maxAcquisitionSamples;
    results = add_result(results, experiment, "sample_count", "hard", sampleCountOk, data.n, cfg.mcu.maxAcquisitionSamples, ...
        "returned sample count must be positive and within maxAcquisitionSamples");
end

function results = validate_timing(data, cfg, experiment, results)
    dIndex = diff(data.sampleIndex);
    indexOk = isempty(dIndex) || all(dIndex == 1);
    badIndexFraction = fraction(dIndex ~= 1);
    results = add_result(results, experiment, "sample_index_monotonic", "hard", indexOk, badIndexFraction, 0, ...
        "sampleIndex must increase by exactly one within each experiment");

    tsDiff = diff(data.timestampUs);
    timestampOk = isempty(tsDiff) || all(isfinite(tsDiff) & tsDiff > 0);
    results = add_result(results, experiment, "timestamp_monotonic", "hard", timestampOk, min_or_nan(tsDiff), 0, ...
        "timestampUs must be strictly increasing");

    validDt = isfinite(data.dtUs) & data.dtUs > 0;
    results = add_result(results, experiment, "dt_positive", "hard", all(validDt), fraction(~validDt), 0, ...
        "dtUs must be positive and finite");

    if data.n >= 3
        dtFromTimestamp = data.timestampDtSeconds(2:end);
        dtReported = data.dtSeconds(2:end);
        mismatch = abs(dtReported - dtFromTimestamp) ./ max(dtFromTimestamp, eps);
        mismatchFraction = fraction(mismatch > cfg.policy.maxDtTimestampMismatchFraction);
        ok = mismatchFraction == 0;
        results = add_result(results, experiment, "dt_matches_timestamp", "hard", ok, mismatchFraction, 0, ...
            "dtUs should match timestampUs differences except for first sample");

        medDt = median(dtFromTimestamp, 'omitnan');
        jitter = abs(dtFromTimestamp - medDt) ./ max(medDt, eps);
        jitterP95 = percentile_local(jitter, 95);
        okJitter = jitterP95 <= cfg.policy.maxTimestampJitterFraction;
        results = add_result(results, experiment, "timestamp_jitter_p95", "diagnostic", okJitter, jitterP95, cfg.policy.maxTimestampJitterFraction, ...
            "timestamp jitter p95 relative to median sample period");
    end
end

function results = validate_command_echo(data, cfg, experiment, results)
    err = abs(data.commandEcho - data.commandRequested);
    badFraction = fraction(err > cfg.policy.maxCommandEchoError);
    ok = badFraction == 0;
    results = add_result(results, experiment, "command_echo_matches", "hard", ok, badFraction, 0, ...
        "commandEcho must match the command vector sent by MATLAB");
end

function results = validate_count_integrity(data, cfg, experiment, results)
    expectedDelta = [data.deltaCount(1); diff(data.encoderCount)];
    mismatch = data.deltaCount ~= expectedDelta;
    if numel(mismatch) >= 1
        mismatch(1) = false; % first delta may be relative to prior acquisition state
    end
    mismatchFraction = fraction(mismatch);
    ok = mismatchFraction <= cfg.policy.maxDeltaCountMismatchFraction;
    results = add_result(results, experiment, "delta_count_matches_encoder_count", "hard", ok, mismatchFraction, cfg.policy.maxDeltaCountMismatchFraction, ...
        "deltaCount must equal sample-to-sample encoderCount difference, excluding first sample");
end

function results = validate_estimator_validity(data, cfg, experiment, results)
    invalidFraction = fraction(~data.estimatorValid);
    ok = invalidFraction <= cfg.policy.maxEstimatorInvalidFraction;
    results = add_result(results, experiment, "estimator_valid_fraction", "hard", ok, invalidFraction, cfg.policy.maxEstimatorInvalidFraction, ...
        "too many samples marked estimatorValid=false");
end

function velocity = compute_count_derived_velocity(data, cfg)
    velocity = struct();
    velocity.countDerived = cfg.encoder.velocitySign * data.deltaCount .* data.anglePerCount ./ max(data.dtSeconds, eps);
    velocity.validForSamplewise = data.estimatorValid & isfinite(data.velocity) & isfinite(velocity.countDerived) & ...
        abs(data.deltaCount) >= cfg.policy.minReliableDeltaCounts & data.dtSeconds > 0;
    medianDt = median(data.dtSeconds(data.dtSeconds > 0 & isfinite(data.dtSeconds)), 'omitnan');
    if isempty(medianDt) || ~isfinite(medianDt)
        medianDt = NaN;
    end
    velocity.quantumRadPerSec = data.anglePerCount / max(medianDt, eps);
    velocity.methodRegionThresholds = method_region_thresholds(cfg);
    velocity.lowCountMoving = data.estimatorValid & isfinite(data.velocity) & abs(data.deltaCount) > 0 & ...
        abs(data.deltaCount) < cfg.policy.minReliableDeltaCounts;
    velocity.reliableCountMoving = data.estimatorValid & isfinite(data.velocity) & ...
        abs(data.deltaCount) >= cfg.policy.minReliableDeltaCounts;
end

function results = validate_velocity_finiteness(data, ~, experiment, results)
    validRows = data.estimatorValid;
    bad = validRows & ~isfinite(data.velocity);
    ok = ~any(bad);
    results = add_result(results, experiment, "velocity_finite_when_valid", "hard", ok, fraction(bad), 0, ...
        "velocityRadPerSec must be finite whenever estimatorValid is true");
end

function results = validate_velocity_method_codes(data, cfg, experiment, results)
    validCodes = velocity_method_known_codes(cfg);
    unknown = ~ismember(data.velocityMethod, validCodes);
    fracUnknown = fraction(unknown);
    ok = fracUnknown <= cfg.policy.maxUnknownVelocityMethodFraction;
    results = add_result(results, experiment, "velocity_method_codes_known", "hard", ok, fracUnknown, cfg.policy.maxUnknownVelocityMethodFraction, ...
        sprintf('velocityMethod must use configured codes: invalid=%d, M=%d, T=%d, hybrid=%d, held=%d, zero=%d', ...
        cfg.encoder.methodCode.invalid, cfg.encoder.methodCode.mMethod, cfg.encoder.methodCode.tMethod, ...
        cfg.encoder.methodCode.hybridBlend, cfg.encoder.methodCode.heldLast, cfg.encoder.methodCode.zeroNoRecentEdge));
end

function results = validate_mt_method_selection(data, velocity, cfg, experiment, results)
    codes = cfg.encoder.methodCode;
    thresholds = velocity.methodRegionThresholds;
    absDelta = abs(data.deltaCount);
    validFinite = data.estimatorValid & isfinite(data.velocity) & isfinite(data.deltaCount);

    invalidExpected = ~data.estimatorValid;
    zeroExpected = validFinite & absDelta == 0 & abs(data.velocity) <= eps;
    periodHoldExpected = validFinite & absDelta == 0 & ~zeroExpected;
    periodOnlyExpected = validFinite & absDelta > 0 & absDelta <= thresholds.periodOnlyMaxCount;
    hybridExpected = validFinite & absDelta > thresholds.periodOnlyMaxCount & absDelta < thresholds.countOnlyMinCount;
    countOnlyExpected = validFinite & absDelta >= thresholds.countOnlyMinCount;

    nominalHybridWeight = (absDelta - thresholds.periodOnlyMaxCount) ./ ...
        max(thresholds.countOnlyMinCount - thresholds.periodOnlyMaxCount, eps);
    countDominanceRequested = nominalHybridWeight > cfg.encoder.countDominanceThreshold;
    ungatedHybridExpected = hybridExpected & ~countDominanceRequested;
    gatedHybridExpected = hybridExpected & countDominanceRequested;

    expectedKnown = invalidExpected | zeroExpected | periodHoldExpected | periodOnlyExpected | ...
        ungatedHybridExpected | gatedHybridExpected | countOnlyExpected;
    if nnz(expectedKnown) < cfg.policy.minMethodSelectionSamples
        results = add_result(results, experiment, "mt_method_selection", "diagnostic", true, nnz(expectedKnown), cfg.policy.minMethodSelectionSamples, ...
            "not enough samples to validate firmware M/T method selection");
        return;
    end

    wrong = false(data.n, 1);
    wrong(invalidExpected) = data.velocityMethod(invalidExpected) ~= codes.invalid;
    wrong(zeroExpected) = data.velocityMethod(zeroExpected) ~= codes.zeroNoRecentEdge;
    wrong(periodHoldExpected) = ~(data.velocityMethod(periodHoldExpected) == codes.tMethod | ...
        data.velocityMethod(periodHoldExpected) == codes.heldLast);
    wrong(periodOnlyExpected) = data.velocityMethod(periodOnlyExpected) ~= codes.tMethod;
    wrong(ungatedHybridExpected) = data.velocityMethod(ungatedHybridExpected) ~= codes.hybridBlend;
    wrong(gatedHybridExpected) = ~(data.velocityMethod(gatedHybridExpected) == codes.hybridBlend | ...
        data.velocityMethod(gatedHybridExpected) == codes.tMethod);
    wrong(countOnlyExpected) = ~(data.velocityMethod(countOnlyExpected) == codes.mMethod | ...
        data.velocityMethod(countOnlyExpected) == codes.tMethod);

    wrongFraction = nnz(wrong & expectedKnown) / max(nnz(expectedKnown), 1);
    ok = wrongFraction <= cfg.policy.maxWrongVelocityMethodFraction;
    severity = "hard";
    detail = sprintf(['expected invalid on invalid samples, zero on stopped samples, T for 1..%.6g counts, ' ...
        'hybrid for ungated %.6g..%.6g counts, hybrid/T for gated hybrid, and M/T for >=%.6g counts; ' ...
        'invalid=%d, zero=%d, T=%d, held=%d, hybrid=%d, gatedHybrid=%d, countOnly=%d'], ...
        thresholds.periodOnlyMaxCount, thresholds.hybridMinCount, thresholds.hybridMaxCount, ...
        thresholds.countOnlyMinCount, nnz(invalidExpected), nnz(zeroExpected), nnz(periodOnlyExpected), ...
        nnz(periodHoldExpected), nnz(ungatedHybridExpected), nnz(gatedHybridExpected), nnz(countOnlyExpected));
    results = add_result(results, experiment, "mt_method_selection", severity, ok, wrongFraction, cfg.policy.maxWrongVelocityMethodFraction, detail);
end

function results = validate_t_method_pulse_timing(data, ~, cfg, experiment, results)
    codes = cfg.encoder.methodCode;
    tMoving = data.estimatorValid & isfinite(data.velocity) & data.velocityMethod == codes.tMethod & abs(data.deltaCount) > 0;
    if nnz(tMoving) < cfg.policy.minTMethodPulseEvents
        results = add_result(results, experiment, "t_method_velocity_sign_consistency", "diagnostic", true, nnz(tMoving), cfg.policy.minTMethodPulseEvents, ...
            "not enough moving T-method samples for sign validation");
        results = add_result(results, experiment, "t_method_pulse_timing_consistency", "diagnostic", true, nnz(tMoving), cfg.policy.minTMethodPulseEvents, ...
            "VDB1 does not include ISR pulsePeriodUs, so pulse timing cannot be hard-validated from sample timestamps");
        return;
    end

    expectedSign = sign(cfg.encoder.velocitySign * data.deltaCount(tMoving));
    actualSign = sign(data.velocity(tMoving));
    badSign = expectedSign ~= 0 & actualSign ~= expectedSign;
    mismatchFraction = fraction(badSign);
    ok = mismatchFraction <= cfg.policy.maxTMethodSignMismatchFraction;
    results = add_result(results, experiment, "t_method_velocity_sign_consistency", "hard", ok, mismatchFraction, cfg.policy.maxTMethodSignMismatchFraction, ...
        "moving T-method velocity sign must match encoder count direction");
    results = add_result(results, experiment, "t_method_pulse_timing_consistency", "diagnostic", true, nnz(tMoving), cfg.policy.minTMethodPulseEvents, ...
        "VDB1 contains sample timestamps, not ISR pulsePeriodUs; expose pulsePeriodUs in firmware to hard-check T-period timing");
end

function results = validate_velocity_samplewise(data, velocity, cfg, experiment, results)
    mask = velocity.validForSamplewise;
    if nnz(mask) < 5
        results = add_result(results, experiment, "samplewise_velocity_consistency", "diagnostic", true, NaN, NaN, ...
            "not enough reliable-count samples for samplewise velocity comparison");
        return;
    end
    err = abs(data.velocity(mask) - velocity.countDerived(mask));
    scale = max(abs(velocity.countDerived(mask)), velocity.quantumRadPerSec);
    rel = err ./ max(scale, eps);
    p95 = percentile_local(rel, 95);
    ok = p95 <= cfg.policy.maxSampleWiseVelocityRelativeErrorP95;
    severity = "diagnostic";
    if cfg.policy.enforceSampleWiseVelocityConsistency
        severity = "hard";
    end
    results = add_result(results, experiment, "samplewise_velocity_consistency", severity, ok, p95, cfg.policy.maxSampleWiseVelocityRelativeErrorP95, ...
        "reported velocity compared with one-sample count-derived velocity on reliable-count samples");
end

function results = validate_integral_consistency(data, ~, cfg, experiment, results)
    % Whole-experiment net displacement can cancel out on up/down commands, so keep
    % the net check as diagnostic and add a non-overlapping windowed integral check.
    valid = data.estimatorValid & isfinite(data.velocity) & isfinite(data.dtSeconds) & data.dtSeconds > 0;
    totalCounts = data.encoderCount(end) - data.encoderCount(1);
    totalAngleFromCounts = cfg.encoder.velocitySign * totalCounts * data.anglePerCount;
    totalAngleFromVelocity = sum(data.velocity(valid) .* data.dtSeconds(valid), 'omitnan');
    enoughNetMotion = abs(totalCounts) >= cfg.policy.minDynamicCountsForIntegralCheck;

    if enoughNetMotion
        err = abs(totalAngleFromVelocity - totalAngleFromCounts);
        relErr = err / max(abs(totalAngleFromCounts), data.anglePerCount);
        ok = relErr <= cfg.policy.maxIntegralRelativeError;
        results = add_result(results, experiment, "velocity_integral_matches_net_counts", "diagnostic", ok, relErr, cfg.policy.maxIntegralRelativeError, ...
            "whole-experiment velocity integral versus net encoder displacement; diagnostic because up/down motion can cancel");
    else
        results = add_result(results, experiment, "velocity_integral_matches_net_counts", "diagnostic", true, abs(totalCounts), cfg.policy.minDynamicCountsForIntegralCheck, ...
            "not enough net encoder displacement for whole-experiment integral check");
    end

    windowSamples = max(3, round(cfg.policy.integralWindowSeconds * cfg.acquisition.sampleRateHz));
    relErrors = [];
    windowCount = 0;
    for first = 2:windowSamples:data.n
        last = min(data.n, first + windowSamples - 1);
        if last <= first
            continue;
        end
        idx = first:last;
        countTravel = data.encoderCount(last) - data.encoderCount(first-1);
        if abs(countTravel) < cfg.policy.minDynamicCountsForWindowIntegralCheck
            continue;
        end
        validWindow = valid(idx);
        if nnz(validWindow) < max(3, round(0.5 * numel(idx)))
            continue;
        end
        angleFromCounts = cfg.encoder.velocitySign * countTravel * data.anglePerCount;
        angleFromVelocity = sum(data.velocity(idx(validWindow)) .* data.dtSeconds(idx(validWindow)), 'omitnan');
        relErrors(end+1,1) = abs(angleFromVelocity - angleFromCounts) / max(abs(angleFromCounts), data.anglePerCount); %#ok<AGROW>
        windowCount = windowCount + 1;
    end

    if isempty(relErrors)
        results = add_result(results, experiment, "velocity_window_integral_matches_counts", "diagnostic", true, 0, cfg.policy.minDynamicCountsForWindowIntegralCheck, ...
            "no dynamic windows had enough net count displacement for segment/window integral validation");
        return;
    end

    p95 = percentile_local(relErrors, 95);
    ok = p95 <= cfg.policy.maxWindowIntegralRelativeErrorP95;
    results = add_result(results, experiment, "velocity_window_integral_matches_counts", "hard", ok, p95, cfg.policy.maxWindowIntegralRelativeErrorP95, ...
        sprintf('windowed velocity integral should match encoder displacement; windows tested=%d, window=%.3g s', windowCount, cfg.policy.integralWindowSeconds));
end

function results = validate_velocity_sign(data, ~, cfg, experiment, results)
    mask = data.estimatorValid & abs(data.deltaCount) >= cfg.policy.minReliableDeltaCounts & abs(data.velocity) > 0;
    if nnz(mask) < 5
        results = add_result(results, experiment, "velocity_sign_matches_count_direction", "diagnostic", true, nnz(mask), 5, ...
            "not enough reliable-count samples for sign check");
        return;
    end
    expectedSign = sign(cfg.encoder.velocitySign * data.deltaCount(mask));
    actualSign = sign(data.velocity(mask));
    mismatchFraction = fraction(expectedSign ~= 0 & actualSign ~= 0 & expectedSign ~= actualSign);
    ok = mismatchFraction <= cfg.policy.maxSignMismatchFraction;
    results = add_result(results, experiment, "velocity_sign_matches_count_direction", "hard", ok, mismatchFraction, cfg.policy.maxSignMismatchFraction, ...
        "reported velocity sign must match encoder count direction after configured velocitySign");
end

function results = validate_no_motion_behavior(data, velocity, cfg, experiment, results)
    % Do not classify every zero-deltaCount gap as no-motion. T-method may
    % legitimately hold/report velocity between encoder count events. Only use
    % inactive-command, long zero-count windows as true stopped evidence.
    inactiveCommand = abs(data.commandRequested - cfg.command.inactive) <= cfg.policy.maxCommandEchoError;
    candidateStop = inactiveCommand & data.deltaCount == 0;
    noMotionRuns = find_boolean_runs(candidateStop, cfg.policy.noMotionRunMinSamples);
    if isempty(noMotionRuns)
        results = add_result(results, experiment, "no_motion_velocity_behavior", "diagnostic", true, 0, 0, ...
            "no long inactive-command zero-deltaCount windows found; zero-count gaps during motion are not treated as no-motion");
        return;
    end

    guard = cfg.policy.methodSwitchGuardSamples;
    badCount = 0;
    totalCount = 0;
    threshold = cfg.policy.noMotionVelocityQuantumMultiplier * max(velocity.quantumRadPerSec, eps);
    for i = 1:size(noMotionRuns, 1)
        idx = (noMotionRuns(i,1)+guard):(noMotionRuns(i,2)-guard);
        idx = idx(idx >= 1 & idx <= data.n);
        if isempty(idx)
            continue;
        end
        valid = data.estimatorValid(idx);
        bad = valid & abs(data.velocity(idx)) > threshold;
        badCount = badCount + nnz(bad);
        totalCount = totalCount + nnz(valid);
    end

    frac = 0;
    if totalCount > 0
        frac = badCount / totalCount;
    end
    ok = frac <= cfg.policy.maxNoMotionNonzeroVelocityFraction;
    severity = "diagnostic";
    if struct_has_member(experiment, "metadata") && ...
            struct_has_member(experiment.metadata, "coverageMode") && ...
            string(experiment.metadata.coverageMode) == "idle"
        severity = "hard";
    end
    results = add_result(results, experiment, "no_motion_velocity_behavior", severity, ok, frac, cfg.policy.maxNoMotionNonzeroVelocityFraction, ...
        "inactive-command zero-count windows should not report sustained nonzero velocity; zero-count gaps during motion are ignored");
end

function results = validate_method_switching(data, velocity, cfg, experiment, results)
    switchIdx = find([false; diff(data.velocityMethod) ~= 0]);
    if isempty(switchIdx)
        results = add_result(results, experiment, "velocity_method_switch_discontinuity", "diagnostic", true, 0, 0, ...
            "no velocityMethod switches detected");
        return;
    end

    jumps = [];
    for i = 1:numel(switchIdx)
        k = switchIdx(i);
        if k <= 1 || k > data.n
            continue;
        end
        jumps(end+1,1) = abs(data.velocity(k) - data.velocity(k-1)); %#ok<AGROW>
    end
    if isempty(jumps)
        p95 = 0;
    else
        p95 = percentile_local(jumps, 95) / max(velocity.quantumRadPerSec, eps);
    end
    limit = cfg.policy.maxMethodSwitchJumpQuantumMultiplier;
    ok = p95 <= limit;
    results = add_result(results, experiment, "velocity_method_switch_discontinuity", "diagnostic", ok, p95, limit, ...
        "velocity jumps at estimator method switches, normalized by count velocity quantum");
end

function results = estimate_estimator_lag(data, velocity, cfg, experiment, results)
    mask = data.estimatorValid & isfinite(data.velocity) & isfinite(velocity.countDerived);
    if nnz(mask) < 20 || std(data.velocity(mask), 0, 'omitnan') <= eps || std(velocity.countDerived(mask), 0, 'omitnan') <= eps
        results = add_result(results, experiment, "estimated_velocity_lag", "diagnostic", true, NaN, cfg.policy.maxAllowedEstimatorLagSeconds, ...
            "not enough dynamic variation to estimate lag");
        return;
    end

    x = velocity.countDerived(mask);
    y = data.velocity(mask);
    dt = median(data.dtSeconds(mask), 'omitnan');
    [bestLagSamples, bestCorr] = best_lag_by_correlation(x, y, cfg.policy.maxLagSearchSamples);
    lagSeconds = bestLagSamples * dt;

    ok = abs(lagSeconds) <= cfg.policy.maxAllowedEstimatorLagSeconds || abs(bestCorr) < cfg.policy.minLagCorrelationForHardFailure;
    severity = "hard";
    results = add_result(results, experiment, "estimated_velocity_lag", severity, ok, lagSeconds, cfg.policy.maxAllowedEstimatorLagSeconds, ...
        sprintf('best lag by count-derived velocity correlation; corr=%.4g', bestCorr));
end

function results = validate_experiment_coverage(data, ~, cfg, experiment, results)
    mode = "diagnostic";
    if struct_has_member(experiment, "metadata") && ...
            struct_has_member(experiment.metadata, "coverageMode")
        mode = string(experiment.metadata.coverageMode);
    end

    absCountTravel = sum(abs(diff(data.encoderCount)), 'omitnan');
    netCountTravel = data.encoderCount(end) - data.encoderCount(1);
    reliableMovingMask = data.estimatorValid & abs(data.deltaCount) >= cfg.policy.minReliableDeltaCounts & isfinite(data.velocity);
    validMovingMask = data.estimatorValid & abs(data.deltaCount) > 0 & isfinite(data.velocity);
    movingReliableSamples = nnz(reliableMovingMask);
    validMovingSamples = nnz(validMovingMask);
    movingMethods = data.velocityMethod(validMovingMask);
    movingNonzeroMethodSamples = nnz(movingMethods == cfg.encoder.methodCode.mMethod | ...
        movingMethods == cfg.encoder.methodCode.tMethod | ...
        movingMethods == cfg.encoder.methodCode.hybridBlend | ...
        movingMethods == cfg.encoder.methodCode.heldLast);

    switch mode
        case "idle"
            ok = absCountTravel <= cfg.coverage.minIdleAbsCounts;
            results = add_result(results, experiment, "coverage_idle_no_motion", "hard", ok, absCountTravel, cfg.coverage.minIdleAbsCounts, ...
                "idle coverage requires no encoder count travel");

        case "scout"
            ok = absCountTravel >= cfg.coverage.minScoutActiveCounts;
            results = add_result(results, experiment, "coverage_scout_motion_found", "hard", ok, absCountTravel, cfg.coverage.minScoutActiveCounts, ...
                "activation scout must produce at least one usable moving command level");

        case "dynamic"
            okCounts = absCountTravel >= cfg.coverage.minDynamicAbsCounts;
            results = add_result(results, experiment, "coverage_dynamic_count_travel", "hard", okCounts, absCountTravel, cfg.coverage.minDynamicAbsCounts, ...
                "dynamic experiment must produce enough encoder counts to validate moving behavior");
            okMoving = validMovingSamples >= cfg.coverage.minMovingValidVelocitySamples;
            results = add_result(results, experiment, "coverage_dynamic_moving_samples", "hard", okMoving, validMovingSamples, cfg.coverage.minMovingValidVelocitySamples, ...
                "dynamic experiment must contain enough valid moving velocity samples");
            okReliable = movingReliableSamples >= cfg.coverage.minMovingReliableSamples;
            results = add_result(results, experiment, "coverage_reliable_count_samples", "diagnostic", okReliable, movingReliableSamples, cfg.coverage.minMovingReliableSamples, ...
                "dynamic experiment should contain enough multi-count samples for strong samplewise checks");
            okMethod = movingNonzeroMethodSamples >= cfg.coverage.minMovingVelocityMethodSamples;
            results = add_result(results, experiment, "coverage_moving_velocity_method", "hard", okMethod, movingNonzeroMethodSamples, cfg.coverage.minMovingVelocityMethodSamples, ...
                "moving samples should use configured M/T/hybrid/held velocityMethod codes");

        case "low_dynamic"
            okCounts = absCountTravel >= cfg.coverage.minLowDynamicAbsCounts;
            results = add_result(results, experiment, "coverage_low_speed_count_travel", "hard", okCounts, absCountTravel, cfg.coverage.minLowDynamicAbsCounts, ...
                "low-speed experiment must produce enough counts; otherwise low-speed moving behavior was not tested");
            okMoving = validMovingSamples >= cfg.coverage.minMovingValidVelocitySamples;
            results = add_result(results, experiment, "coverage_low_speed_moving_samples", "hard", okMoving, validMovingSamples, cfg.coverage.minMovingValidVelocitySamples, ...
                "low-speed experiment must contain enough valid moving samples");
            okMethod = movingNonzeroMethodSamples >= max(1, round(0.5 * cfg.coverage.minMovingVelocityMethodSamples));
            results = add_result(results, experiment, "coverage_low_speed_velocity_method", "diagnostic", okMethod, movingNonzeroMethodSamples, max(1, round(0.5 * cfg.coverage.minMovingVelocityMethodSamples)), ...
                "low-speed moving samples should report configured M/T/hybrid/held velocityMethod codes when motion occurs");

        otherwise
            results = add_result(results, experiment, "coverage_diagnostic_only", "diagnostic", true, absCountTravel, 0, ...
                sprintf('coverage mode %s is diagnostic-only; net count travel %.6g', mode, netCountTravel));
    end
end

function runs = find_boolean_runs(mask, minLength)
    mask = logical(mask(:));
    d = diff([false; mask; false]);
    starts = find(d == 1);
    ends = find(d == -1) - 1;
    lengths = ends - starts + 1;
    keep = lengths >= minLength;
    runs = [starts(keep), ends(keep)];
end

function [bestLag, bestCorr] = best_lag_by_correlation(x, y, maxLag)
    x = double(x(:));
    y = double(y(:));
    bestLag = 0;
    bestCorr = -Inf;
    for lag = -maxLag:maxLag
        if lag < 0
            xs = x(1:end+lag);
            ys = y(1-lag:end);
        elseif lag > 0
            xs = x(1+lag:end);
            ys = y(1:end-lag);
        else
            xs = x;
            ys = y;
        end
        if numel(xs) < 5
            continue;
        end
        c = correlation_scalar(xs, ys);
        if abs(c) > abs(bestCorr) || isinf(bestCorr)
            bestCorr = c;
            bestLag = lag;
        end
    end
    if isinf(bestCorr)
        bestCorr = NaN;
        bestLag = NaN;
    end
end

function c = correlation_scalar(x, y)
    x = double(x(:));
    y = double(y(:));
    good = isfinite(x) & isfinite(y);
    x = x(good);
    y = y(good);
    if numel(x) < 3
        c = NaN;
        return;
    end
    x = x - mean(x, 'omitnan');
    y = y - mean(y, 'omitnan');
    denom = sqrt(sum(x.^2, 'omitnan') * sum(y.^2, 'omitnan'));
    if denom <= eps
        c = NaN;
    else
        c = sum(x .* y, 'omitnan') / denom;
    end
end

function results = empty_result_table()
    results = table( ...
        strings(0,1), strings(0,1), strings(0,1), strings(0,1), strings(0,1), ...
        zeros(0,1), zeros(0,1), strings(0,1), ...
        'VariableNames', {'experimentName','checkId','severity','status','passFailText','value','limit','detail'});
end

function results = add_result(results, experiment, checkId, severity, passed, value, limit, detail)
    row = table( ...
        string(experiment.name), string(checkId), string(severity), pass_status(passed), string_pass_fail(passed), ...
        double(value), double(limit), string(detail), ...
        'VariableNames', results.Properties.VariableNames);
    results = [results; row];
end

function s = pass_status(passed)
    if logical(passed)
        s = "PASS";
    else
        s = "FAIL";
    end
end

function s = string_pass_fail(passed)
    if logical(passed)
        s = "✅ PASS";
    else
        s = "❌ FAIL";
    end
end

function summary = summarize_experiment_results(results, experiment, prepared)
    hardFailed = strcmp(results.severity, "hard") & strcmp(results.status, "FAIL");
    diagnosticFailed = strcmp(results.severity, "diagnostic") & strcmp(results.status, "FAIL");
    coverageRows = startsWith(results.checkId, "coverage_");
    coverageFailed = coverageRows & strcmp(results.status, "FAIL");
    summary = table( ...
        string(experiment.name), string(experiment.metadata.coverageMode), numel(experiment.commandVector), ...
        nnz(hardFailed), nnz(diagnosticFailed), nnz(coverageFailed), ...
        sum(abs(diff(double(prepared.T.encoderCount))), 'omitnan'), ...
        prepared.T.encoderCount(end) - prepared.T.encoderCount(1), ...
        mean(prepared.estimatorValid), ...
        'VariableNames', {'experimentName','coverageMode','sampleCount','hardFailed','diagnosticFailed','coverageFailed','absoluteCountTravel','netCountTravel','estimatorValidFraction'});
end

function print_experiment_summary(summary)
    fprintf('  hard failures:          %d\n', summary.hardFailed(1));
    fprintf('  diagnostic failures:    %d\n', summary.diagnosticFailed(1));
    fprintf('  coverage failures:      %d\n', summary.coverageFailed(1));
    fprintf('  coverage mode:          %s\n', summary.coverageMode(1));
    fprintf('  absolute count travel:  %.0f counts\n', summary.absoluteCountTravel(1));
    fprintf('  net count travel:       %.0f counts\n', summary.netCountTravel(1));
    fprintf('  estimator valid frac:   %.3f\n', summary.estimatorValidFraction(1));
end

function print_final_summary(experimentSummaries, allResults)
    fprintf('\nExperiment summary\n');
    fprintf('  idx | hard fail | diag fail | cov fail | valid frac | abs counts | net counts | mode        | name\n');
    fprintf('  ----+-----------+-----------+----------+------------+------------+------------+-------------+-----------------------------\n');
    for i = 1:height(experimentSummaries)
        fprintf('  %3d | %9d | %9d | %8d | %10.3f | %10.0f | %10.0f | %-11s | %s\n', ...
            i, experimentSummaries.hardFailed(i), experimentSummaries.diagnosticFailed(i), experimentSummaries.coverageFailed(i), ...
            experimentSummaries.estimatorValidFraction(i), experimentSummaries.absoluteCountTravel(i), ...
            experimentSummaries.netCountTravel(i), experimentSummaries.coverageMode(i), experimentSummaries.experimentName(i));
    end

    hardFailed = allResults(strcmp(allResults.severity, "hard") & strcmp(allResults.status, "FAIL"), :);
    diagFailed = allResults(strcmp(allResults.severity, "diagnostic") & strcmp(allResults.status, "FAIL"), :);
    fprintf('\nFinal check counts\n');
    fprintf('  hard failures:          %d\n', height(hardFailed));
    fprintf('  diagnostic failures:    %d\n', height(diagFailed));

    if height(hardFailed) > 0
        fprintf('\nHard failures\n');
        for i = 1:height(hardFailed)
            fprintf('  - %s | %s | value %.6g, limit %.6g | %s\n', ...
                hardFailed.experimentName(i), hardFailed.checkId(i), hardFailed.value(i), hardFailed.limit(i), hardFailed.detail(i));
        end
    end
end

function write_full_validation_report(cfg, experimentSummaries, allResults, allData)
    timestamp = string(datetime("now", "Format", "yyyyMMdd_HHmmss"));
    base = string(sprintf('%s_%s', cfg.report.outputPrefix, timestamp));
    writetable(experimentSummaries, base + "_experiment_summary.csv");
    writetable(allResults, base + "_check_results.csv");
    writetable(allData, base + "_samples.csv");

    fid = fopen(base + "_summary.txt", 'w');
    if fid < 0
        warning('EncoderVelocityValidation:ReportOpenFailed', 'Could not open text report for writing.');
        return;
    end
    cleanupFile = onCleanup(@() fclose(fid));
    fprintf(fid, 'Encoder velocity estimator validation report\n');
    fprintf(fid, 'version: %s\n', cfg.version);
    fprintf(fid, 'target: %s:%d\n', char(core.Firmware.describe_mcu_endpoint(cfg.mcu)), cfg.mcu.port);
    fprintf(fid, 'countsPerMechanicalRev: %.12g\n\n', cfg.encoder.countsPerMechanicalRev);
    for i = 1:height(experimentSummaries)
        fprintf(fid, '%s: hard=%d, diagnostic=%d, samples=%d, validFraction=%.4g\n', ...
            experimentSummaries.experimentName(i), experimentSummaries.hardFailed(i), ...
            experimentSummaries.diagnosticFailed(i), experimentSummaries.sampleCount(i), ...
            experimentSummaries.estimatorValidFraction(i));
    end
end

function f = fraction(mask)
    mask = logical(mask(:));
    if isempty(mask)
        f = 0;
    else
        f = nnz(mask) / numel(mask);
    end
end

function y = percentile_local(x, p)
    x = sort(double(x(:)));
    x = x(isfinite(x));
    if isempty(x)
        y = NaN;
        return;
    end
    p = min(max(p, 0), 100);
    idx = 1 + (numel(x)-1) * p / 100;
    lo = floor(idx);
    hi = ceil(idx);
    if lo == hi
        y = x(lo);
    else
        y = x(lo) + (idx - lo) * (x(hi) - x(lo));
    end
end

function v = min_or_nan(x)
    x = x(isfinite(x));
    if isempty(x)
        v = NaN;
    else
        v = min(x);
    end
end
