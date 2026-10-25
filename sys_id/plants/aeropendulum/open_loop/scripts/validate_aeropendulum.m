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
planner = SystemDynamicsPlanner( ...
    AeropendulumSystemDynamicsInputPolicy(stepCommandUs), cfg, protocol);
plan = planner.run();
rawRuns = struct('OutputSanity', {cell(0, 1)}, 'SystemDynamics', {cell(0, 1)}, ...
    'NoiseProfile', {cell(0, 1)});
aeropendulumValidation = struct('Protocol', protocol, 'StepCommandUs', stepCommandUs, ...
    'OutputSanity', [], 'SystemDynamics', [], 'SampleRateAudit', [], 'NoiseProfile', [], ...
    'RawRuns', rawRuns, 'Passed', false);
aeropendulumValidation.StepSelection = stepSelection;
aeropendulumValidation.ThrustMapPath = thrustMapPath;
workflowTimer = tic;
currentStage = "OutputSanity";
try
    %% Stage 1: validate output with a staircase up to the energy-bounded step.
    outputSanityAnalysis = AeropendulumOutputSanityAnalysis( ...
        cfg, protocol, thrustMapArtifact.thrustMapFitNewton);
    outputSanity = outputSanityAnalysis.run();
    aeropendulumValidation.OutputSanity = outputSanity;
    rawRuns.OutputSanity = outputSanity.RawRuns;

    %% Stage 2: validate the physics-selected powered step response.
    currentStage = "SystemDynamics";
    acquirer = SystemDynamicsAcquisition(cfg, protocol);
    dataset = acquirer.run_candidate(plan, 1);
    rawRuns.SystemDynamics{end + 1, 1} = dataset.RawRun;
    analysis = SystemDynamicsAnalysis(cfg, SopdtStepResponseFitter());
    aeropendulumValidation.SystemDynamics = analysis.run(dataset);

    %% Stage 3: sample-rate checks use the fitted step dynamics.
    currentStage = "SampleRateAudit";
    audit = SampleRateAudit(cfg, aeropendulumValidation.SystemDynamics);
    aeropendulumValidation.SampleRateAudit = audit.run();

    %% Stage 4: reuse free-rig noise windows, then measure clamped motor vibration.
    currentStage = "NoiseProfile";
    % Completed acquisitions stop the motor before this manual setup pause.
    input('Motor is off. Clamp the rig securely, then press Enter to begin the vibration measurement.', 's');
    noiseAnalysis = AeropendulumNoiseProfileAnalysis( ...
        cfg, protocol, aeropendulumValidation.SystemDynamics);
    noiseProfile = noiseAnalysis.run();
    aeropendulumValidation.NoiseProfile = noiseProfile;
    rawRuns.NoiseProfile{end + 1, 1} = noiseProfile.RawRun;

    aeropendulumValidation.RawRuns = rawRuns;
    NoiseProfileAnalysis.require_clean_signal(noiseProfile);
    aeropendulumValidation.Passed = true;
    fprintf('\nAeropendulum validation completed in %.2f seconds.\n', toc(workflowTimer));
catch validationError
    fprintf('\nAeropendulum validation failed at %s in %.2f seconds.\n', ...
        currentStage, toc(workflowTimer));
    rethrow(validationError);
end

systemDynamics = aeropendulumValidation.SystemDynamics;
