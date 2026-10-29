clc;
clear;
close all;

plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));
mapPath=fullfile(plantRoot,'data','aeropendulum_open_loop.mat');
assert(isfile(mapPath),'AeropendulumValidation:MissingEquilibriumMap', ...
    'Run equilibrium discovery in run_aeropendulum_open_loop before validation.');
snapshot=load(mapPath,'equilibriumMap');
assert(ismember('equilibriumMap',fieldnames(snapshot)), ...
    'AeropendulumValidation:MissingEquilibriumMap', ...
    'The saved open-loop capture has no equilibrium map. Run equilibrium discovery first.');
stepCommandUs=AeropendulumEquilibriumMap.step_command(cfg,snapshot.equilibriumMap);
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
restGuard = acquisition.BaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds);
readFromRest = @(runCfg, runProtocol, commands, runName) ...
    restGuard.acquire(runCfg, runProtocol, commands, runName);
planner = SystemDynamicsPlanner( ...
    stepCommandUs, cfg, protocol);
plan = planner.run();
rawRuns = struct('OutputSanity', {cell(0, 1)}, 'SystemDynamics', {cell(0, 1)}, ...
    'NoiseProfile', {cell(0, 1)}, 'Repeatability', {cell(0, 1)});
repeatabilityCaptures = containers.Map({'RawRuns'}, {cell(0, 1)});
aeropendulumValidation = struct('Protocol', protocol, 'StepCommandUs', stepCommandUs, ...
    'EquilibriumMapPath',mapPath,'EquilibriumMap',snapshot.equilibriumMap, ...
    'OutputSanity', [], 'SystemDynamics', [], 'SampleRateAudit', [], 'NoiseProfile', [], ...
    'FilterDesign', [], 'Repeatability', [], ...
    'RawRuns', rawRuns, 'RequiresFirmwareValidation', false, 'Passed', false);
workflowTimer = tic;
currentStage = "OutputSanity";
try
    %% Stage 1: validate output with a staircase up to the mapped half-excursion step.
    outputSanityAnalysis = OutputSanityAnalysis( ...
        cfg,protocol,readFromRest,AeropendulumOutputSanityPolicy(stepCommandUs));
    outputSanity = outputSanityAnalysis.run();
    aeropendulumValidation.OutputSanity = outputSanity;
    aeropendulumValidation.HangingBaselineRadians = restGuard.BaselineOutput;
    rawRuns.OutputSanity = outputSanity.RawRuns;

    %% Stage 2: validate the mapped powered step response.
    currentStage = "SystemDynamics";
    acquirer = SystemDynamicsAcquisition(cfg, protocol, readFromRest);
    dataset = acquirer.run_candidate(plan, 1);
    rawRuns.SystemDynamics{end + 1, 1} = dataset.RawRun;
    analysis = SystemDynamicsAnalysis(cfg, SopdtStepResponseFitter());
    aeropendulumValidation.SystemDynamics = analysis.run(dataset);

    %% Stage 3: sample-rate checks use the fitted step dynamics.
    currentStage = "SampleRateAudit";
    audit = SampleRateAudit(cfg, aeropendulumValidation.SystemDynamics);
    aeropendulumValidation.SampleRateAudit = audit.run();

    %% Stage 4: resolve free-rig noise.
    currentStage = "NoiseProfile";
    noiseAnalysis = NoiseProfileAnalysis( ...
        AeropendulumNoiseProfilePolicy(aeropendulumValidation.SystemDynamics), ...
        cfg,protocol,aeropendulumValidation.SystemDynamics);
    freeNoiseCapture = noiseAnalysis.prepare_adaptive_free_capture( ...
        @(runCfg, runProtocol, dynamics, profile) acquire_noise_hold_from_rest( ...
            restGuard, runCfg, runProtocol, dynamics, profile));
    rawRuns.NoiseProfile{end + 1, 1} = freeNoiseCapture.RawRun;
    noiseProfile = noiseAnalysis.run_free_step(freeNoiseCapture);
    aeropendulumValidation.NoiseProfile = noiseProfile;
    save_noise_profile_result(plantRoot, cfg, aeropendulumValidation.SystemDynamics, noiseProfile);

    aeropendulumValidation.RawRuns = rawRuns;

    if ~noiseProfile.SteadyState.Established
        error('NoiseProfile:UnsettledResponse', ...
            ['Noise-profile stationarity failed within the observation bound: %s ' ...
             'RMS noise amplitude: %s; in-band noise amplitude: %s. ' ...
             'Review window drift, mean changes and RMS variation before filter design.'], ...
            noiseProfile.SteadyState.Reason, ...
            reporting.StatusText.pass_fail(noiseProfile.Checks.NoiseAmplitudeClean), ...
            reporting.StatusText.pass_fail(noiseProfile.Checks.InBandNoiseClean));
    end

    dynamicNoise = NoiseProfileAnalysis.acquire_dynamic( ...
        cfg, protocol, aeropendulumValidation.SystemDynamics, readFromRest);
    rawRuns.NoiseProfile = [rawRuns.NoiseProfile; dynamicNoise.RawRuns];
    noiseProfile.DynamicCapture = dynamicNoise;
    aeropendulumValidation.RawRuns = rawRuns;
    steadyPolicy = measurement_filtering.RecordedStepFilterDesignPolicy(cfg,aeropendulumValidation.SystemDynamics,noiseProfile,find(string({cfg.outputs.name})=="rawPitchAngle",1));
    rawColumn = find(string({cfg.outputs.name}) == "rawPitchAngle", 1);
    operationalPolicy = measurement_filtering.OperationalFilterDesignPolicy( ...
        steadyPolicy, dynamicNoise, rawColumn, cfg.validation.noiseProfile.dynamic.maximumNoiseToResponseSpanRatio);
    operationalEvidence = operationalPolicy.prepare();
    noiseProfile = operationalEvidence.Assessment;
    noiseProfile.FreeCapture = freeNoiseCapture;
    noiseProfile.DynamicCapture = dynamicNoise;
    aeropendulumValidation.NoiseProfile = noiseProfile;
    save_noise_profile_result(plantRoot, cfg, aeropendulumValidation.SystemDynamics, noiseProfile);
    fprintf('Operational noise profile clean: %d.\n', noiseProfile.SignalIsClean);

    %% Stage 5: FilterDesign: prepare a replacement only when the measurement is noisy.
    if ~noiseProfile.SignalIsClean
        currentStage = "FilterDesign";
        requirements = struct('SampleRateHz', cfg.mcu.sampleRateHz, ...
            'ProtectedBandUpperHz', 3*max([aeropendulumValidation.SystemDynamics.BandwidthHz, ...
            aeropendulumValidation.SystemDynamics.BandwidthUpperConfidenceHz]), ...
            'NoiseLimits', cfg.validation.noiseProfile);
        policy = operationalPolicy;
        designer = measurement_filtering.MeasurementFilterDesigner(cfg.measurementFilter, requirements, policy);
        filterDesign = designer.run();
        fprintf('\nFilter design %s: %s\n', filterDesign.Status, filterDesign.Reason);
        measurement_filtering.MeasurementFilterDesignReport.print(filterDesign, cfg.measurementFilter, cfg.validation.noiseProfile);
        if filterDesign.RequiresFirmwareValidation
            firmwareRoot = fullfile(fileparts(fileparts(fileparts(plantRoot))), ...
                'firmware', 'plants', 'aeropendulum', 'aeropendulum_common');
            filterDesign.FirmwareHeaderPath = measurement_filtering.MeasurementFilterCodeWriter.write( ...
                fullfile(firmwareRoot, 'src', 'generated_measurement_filter'), ...
                filterDesign.SecondOrderSections, cfg.mcu.sampleRateHz);
            aeropendulumValidation.RequiresFirmwareValidation = true;
            fprintf('%s order %.0f, LPF cutoff %.2f Hz; notch center %.2f Hz, width %.2f Hz; gain error %.3f dB, phase lag %.2f ° (%.4f rad) through %.2f Hz.\n', ...
                filterDesign.Family, filterDesign.Order, filterDesign.CutoffHz, ...
                filterDesign.NotchCenterHz, filterDesign.NotchBandwidthHz, filterDesign.GainErrorDb, ...
                filterDesign.PhaseLagDegrees, deg2rad(filterDesign.PhaseLagDegrees), filterDesign.ProtectedBandUpperHz);
            fprintf('Worst-window replay: RMS %.2f%% of response span; in-band %.2f%%; noise headroom %.1f%% (required %.1f%%).\n', ...
                100*filterDesign.WorstRmsNoiseRatio, 100*filterDesign.WorstInBandNoiseRatio, ...
                100*filterDesign.NoiseHeadroomFraction, 100*cfg.measurementFilter.minimumNoiseHeadroomFraction);
            fprintf('Dynamic noise replay: %.2f%% of response span (limit %.2f%%).\n', ...
                100*filterDesign.Assessment.DynamicMetrics.NoiseRatio, ...
                100*cfg.validation.noiseProfile.dynamic.maximumNoiseToResponseSpanRatio);
            fprintf('Generated firmware filter: %s\n', filterDesign.FirmwareHeaderPath);
        end
        dataRoot = fullfile(plantRoot, 'data');
        if ~isfolder(dataRoot)
            mkdir(dataRoot);
        end
        filterDesign.ArtifactPath = fullfile(dataRoot, 'aeropendulum_filter_design.mat');
        aeropendulumValidation.FilterDesign = filterDesign;
        save(filterDesign.ArtifactPath, 'cfg', 'aeropendulumValidation');
        if filterDesign.RequiresFirmwareValidation
            fprintf('Motor is off. Rebuild and deploy the firmware, then rerun steady and dynamic validation.\n');
            systemDynamics = aeropendulumValidation.SystemDynamics;
            return
        end
    end
    NoiseProfileAnalysis.require_clean_signal(noiseProfile);

    %% Stage 6: independent repeatability acceptance with fresh captures.
    currentStage = "Repeatability";
    repeatabilityPolicy = TwoToneRepeatabilityPolicy(stepCommandUs,signals.ActuatorInput.lower_limit(cfg.actuators));
    readRepeat = @(runCfg, runProtocol, commands, runName) capture_repeatability_run( ...
        runCfg, runProtocol, commands, runName, repeatabilityCaptures, ...
        readFromRest);
    repeatabilityAnalysis = RepeatabilityAnalysis(repeatabilityPolicy, cfg, protocol, ...
        aeropendulumValidation.SystemDynamics, readRepeat);
    aeropendulumValidation.Repeatability = repeatabilityAnalysis.run( ...
        ResultObserver=@(result) save_repeatability_result(plantRoot, cfg, result));
    rawRuns.Repeatability = repeatabilityCaptures('RawRuns');
    aeropendulumValidation.RawRuns = rawRuns;
    aeropendulumValidation.Passed = true;
    fprintf('\nAeropendulum validation completed in %.2f seconds.\n', toc(workflowTimer));
catch validationError
    rawRuns.Repeatability = repeatabilityCaptures('RawRuns');
    aeropendulumValidation.RawRuns = rawRuns;
    fprintf('\nAeropendulum validation failed at %s in %.2f seconds.\n', ...
        currentStage, toc(workflowTimer));
    rethrow(validationError);
end

systemDynamics = aeropendulumValidation.SystemDynamics;

function rawRun = capture_repeatability_run(cfg, protocol, commands, runName, captures, acquireRun)
rawRun = acquireRun(cfg, protocol, commands, runName);
runs = captures('RawRuns');
runs{end + 1, 1} = rawRun;
captures('RawRuns') = runs;
end

function save_repeatability_result(plantRoot, cfg, repeatability)
dataRoot = fullfile(plantRoot, 'data');
if ~isfolder(dataRoot)
    mkdir(dataRoot);
end
artifactPath = fullfile(dataRoot, 'aeropendulum_repeatability.mat');
save(artifactPath, 'cfg', 'repeatability');
fprintf('Saved repeatability captures and diagnostics before the acceptance gate: %s\n', artifactPath);
end

function save_noise_profile_result(plantRoot, cfg, systemDynamics, noiseProfile)
dataRoot = fullfile(plantRoot, 'data');
if ~isfolder(dataRoot)
    mkdir(dataRoot);
end
artifactPath = fullfile(dataRoot, 'aeropendulum_noise_profile.mat');
save(artifactPath, 'cfg', 'systemDynamics', 'noiseProfile');
fprintf('Saved independent noise-profile evidence: %s\n', artifactPath);
end

function capture = acquire_noise_hold_from_rest(restGuard, cfg, protocol, dynamics, profile)
restGuard.wait(cfg, protocol);
capture = NoiseProfileAnalysis.acquire_hold(cfg, protocol, dynamics, profile);
end
