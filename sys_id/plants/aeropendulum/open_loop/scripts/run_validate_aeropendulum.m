clc;
clear;
close all;

plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));
thrustStandRoot = fullfile(fileparts(plantRoot), "thrust_stand");
mapFiles = dir(fullfile(thrustStandRoot, "thrust_stand_static_map_*.mat"));
if isempty(mapFiles)
    error('AeropendulumValidation:MissingThrustMap', ...
        'Run the thrust-stand static-map calibration before validation.');
end
[~, latestIndex] = max([mapFiles.datenum]);
thrustMapPath = fullfile(mapFiles(latestIndex).folder, mapFiles(latestIndex).name);
thrustMapArtifact = load(thrustMapPath, "thrustMapFitNewton");
horizontalHover = AeropendulumHoverAssessment.assess(cfg, thrustMapArtifact.thrustMapFitNewton);
fprintf('Horizontal torque balance (static map): %.3f N required; %.3f N available.\n', ...
    horizontalHover.NominalRequiredThrustNewton, horizontalHover.MaximumMappedThrustNewton);
fprintf('With uncertainty: %.3f N required; %.3f N available.\n', ...
    horizontalHover.ConservativeRequiredThrustNewton, horizontalHover.MaximumConservativeThrustNewton);
if horizontalHover.ConservativeTorqueBalanceFeasible
    fprintf('Static thrust supports conservative horizontal balance at %.0f us.\n', ...
        horizontalHover.ConservativeHoverCommandUs);
elseif horizontalHover.NominalTorqueBalanceFeasible
    fprintf('Nominal horizontal balance is possible at %.0f us, with insufficient uncertainty margin.\n', ...
        horizontalHover.NominalHoverCommandUs);
else
    fprintf('Static thrust is insufficient for horizontal balance within %.0f to %.0f us.\n', ...
        horizontalHover.EvaluatedCommandLimitsUs);
end
fprintf('Reaching and sustained controlled hover remain unverified by the static map.\n');
stepSelection = AeropendulumStepSafety.select_step(cfg, thrustMapArtifact.thrustMapFitNewton);
stepCommandUs = stepSelection.CommandUs;
fprintf('Energy-bounded step: %.0f us; thrust allowance %.0f%%; energy reserve %.0f%%.\n', ...
    stepCommandUs, 100 * stepSelection.ThrustMapRelativeUncertainty, ...
    100 * stepSelection.EnergyReserveFraction);

limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
if size(limits, 1) ~= 1 || stepCommandUs <= limits(1, 1) || stepCommandUs > limits(1, 2)
    error('AeropendulumValidation:InvalidStepCommand', ...
        'The selected step requires one actuator and must be above baseline within its configured limits.');
end
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
restGuard = AeropendulumRestGuard();
readFromRest = @(runCfg, runProtocol, commands, runName) ...
    restGuard.acquire(runCfg, runProtocol, commands, runName);
planner = SystemDynamicsPlanner( ...
    AeropendulumSystemDynamicsInputPolicy(stepCommandUs), cfg, protocol);
plan = planner.run();
rawRuns = struct('OutputSanity', {cell(0, 1)}, 'SystemDynamics', {cell(0, 1)}, ...
    'NoiseProfile', {cell(0, 1)}, 'Repeatability', {cell(0, 1)});
repeatabilityCaptures = containers.Map({'RawRuns'}, {cell(0, 1)});
aeropendulumValidation = struct('Protocol', protocol, 'StepCommandUs', stepCommandUs, ...
    'OutputSanity', [], 'SystemDynamics', [], 'SampleRateAudit', [], 'NoiseProfile', [], ...
    'FilterDesign', [], 'Repeatability', [], 'HorizontalHover', horizontalHover, ...
    'RawRuns', rawRuns, 'RequiresFirmwareValidation', false, 'Passed', false);
aeropendulumValidation.StepSelection = stepSelection;
aeropendulumValidation.ThrustMapPath = thrustMapPath;
workflowTimer = tic;
currentStage = "OutputSanity";
try
    %% Stage 1: validate output with a staircase up to the energy-bounded step.
    outputSanityAnalysis = AeropendulumOutputSanityAnalysis( ...
        cfg, protocol, thrustMapArtifact.thrustMapFitNewton, readFromRest);
    outputSanity = outputSanityAnalysis.run();
    aeropendulumValidation.OutputSanity = outputSanity;
    aeropendulumValidation.HangingBaselineRadians = restGuard.BaselineAngleRadians;
    rawRuns.OutputSanity = outputSanity.RawRuns;

    %% Stage 2: validate the physics-selected powered step response.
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

    %% Stage 4: resolve free-rig noise, with optional clamped motor vibration.
    currentStage = "NoiseProfile";
    noiseAnalysis = AeropendulumNoiseProfileAnalysis( ...
        cfg, protocol, aeropendulumValidation.SystemDynamics);
    freeNoiseCapture = noiseAnalysis.prepare_free_capture(readFromRest);
    rawRuns.NoiseProfile{end + 1, 1} = freeNoiseCapture.RawRun;
    % Completed acquisitions stop the motor before this manual setup pause.
    if cfg.validation.noiseProfile.clampedMeasurementEnabled
        input('Motor is off. Clamp the rig securely, then press Enter to begin the vibration measurement.', 's');
    end
    noiseProfile = noiseAnalysis.run(freeNoiseCapture);
    aeropendulumValidation.NoiseProfile = noiseProfile;
    if noiseProfile.ClampedMeasured
        rawRuns.NoiseProfile{end + 1, 1} = noiseProfile.RawRun;
    end

    aeropendulumValidation.RawRuns = rawRuns;

    %% Stage 5: FilterDesign: prepare a replacement only when the measurement is noisy.
    if ~noiseProfile.SignalIsClean
        currentStage = "FilterDesign";
        designer = AeropendulumFilterDesign(cfg, aeropendulumValidation.SystemDynamics, noiseProfile);
        filterDesign = designer.run();
        fprintf('\nFilter design %s: %s\n', filterDesign.Status, filterDesign.Reason);
        if filterDesign.RequiresFirmwareValidation
            firmwareRoot = fullfile(fileparts(fileparts(fileparts(plantRoot))), ...
                'firmware', 'plants', 'aeropendulum', 'aeropendulum_open_loop');
            filterDesign.FirmwareHeaderPath = MeasurementFilterCodeWriter.write( ...
                fullfile(firmwareRoot, 'src', 'generated_measurement_filter'), ...
                filterDesign.SecondOrderSections, cfg.mcu.sampleRateHz);
            aeropendulumValidation.RequiresFirmwareValidation = true;
            fprintf('Butterworth order %.0f, cutoff %.2f Hz; gain error %.3f dB, phase lag %.2f deg through %.2f Hz.\n', ...
                filterDesign.Order, filterDesign.CutoffHz, filterDesign.GainErrorDb, ...
                filterDesign.PhaseLagDegrees, filterDesign.ProtectedBandUpperHz);
            disp(filterDesign.ClampedSummary);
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
            fprintf('Motor is off. Rebuild and deploy the firmware, then rerun validation before Repeatability.\n');
            systemDynamics = aeropendulumValidation.SystemDynamics;
            return
        end
    end
    NoiseProfileAnalysis.require_clean_signal(noiseProfile);

    %% Stage 6: repeat the same bounded step using the shared repeatability gate.
    currentStage = "Repeatability";
    if noiseProfile.ClampedMeasured
        input('Motor is off. Unclamp the rig and let it hang at rest, then press Enter to begin repeatability.', 's');
    end
    repeatabilityPolicy = AeropendulumRepeatabilityPolicy(stepCommandUs);
    readRepeat = @(runCfg, runProtocol, commands, runName) capture_repeatability_run( ...
        runCfg, runProtocol, commands, runName, repeatabilityCaptures, ...
        readFromRest);
    repeatabilityAnalysis = RepeatabilityAnalysis(repeatabilityPolicy, cfg, protocol, ...
        aeropendulumValidation.SystemDynamics, readRepeat);
    aeropendulumValidation.Repeatability = repeatabilityAnalysis.run();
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
