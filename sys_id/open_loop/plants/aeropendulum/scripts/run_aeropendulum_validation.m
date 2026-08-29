clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

%% Stage 1: calibrate the pitch horizon trigger command.
horizonTriggerCommand = run_horizon_calibration_or_stop(cfg, protocol);
if isempty(horizonTriggerCommand)
    return
end

%% Stage 2: quantify motor and free-body vibration noise before fitting dynamics.
noiseProfile = run_noise_profile(cfg, protocol, horizonTriggerCommand);

%% Stage 3: fit the low-order dynamics from horizon-bounded step candidates.
systemDynamics = run_system_dynamics(cfg, protocol, horizonTriggerCommand);

%% Stage 4: audit the configured sample rate against fitted dynamics.
sampleRateAudit = run_sample_rate_audit(cfg, systemDynamics);

%% Stage 5: audit repeatability under a horizon-bounded dynamic command.
repeatability = run_repeatability( ...
    cfg, ...
    protocol, ...
    systemDynamics, ...
    horizonTriggerCommand);

%% Stage 6: map output range until the pitch-angle stop threshold is reached.
outputRange = run_output_range(cfg, protocol, systemDynamics);

function horizonTriggerCommand = run_horizon_calibration_or_stop(cfg, protocol)
try
    horizonTriggerCommand = run_horizon_calibration(cfg, protocol);
catch calibrationError
    if is_horizon_calibration_stop(calibrationError)
        print_horizon_calibration_stop(cfg, calibrationError);
        horizonTriggerCommand = [];
        return
    end

    rethrow(calibrationError);
end
end

function horizonTriggerCommand = run_horizon_calibration(cfg, protocol)
baselineCommand = cfg.actuator.lowerLimit;
calibrator = AeropendulumHorizonCalibrator(cfg, protocol);
horizonTriggerCommand = calibrator.run(baselineCommand);
end

function tf = is_horizon_calibration_stop(calibrationError)
controlledStopIdentifiers = [
    "Aeropendulum:HorizonNotReached"
    "Aeropendulum:BaselineAtHorizon"
    "Aeropendulum:HorizonTriggerNotRepeatable"
];
tf = any(string(calibrationError.identifier) == controlledStopIdentifiers);
end

function print_horizon_calibration_stop(cfg, calibrationError)
fprintf("\n===================================================\n");
fprintf("    AEROPENDULUM VALIDATION STOPPED                \n");
fprintf("===================================================\n");
fprintf("Reason                    : %s\n", calibrationError.message);
fprintf("Configured actuator range : %.0f -> %.0f %s\n", ...
    cfg.actuator.lowerLimit, ...
    cfg.actuator.upperLimit, ...
    cfg.actuator.units);
fprintf("Full-scale actuator range : %.0f -> %.0f %s\n", ...
    cfg.actuator.fullScaleLowerLimit, ...
    cfg.actuator.fullScaleUpperLimit, ...
    cfg.actuator.units);
fprintf("Operating limit           : %.2f%%\n", ...
    cfg.actuator.operatingLimitPercent);
fprintf("Calibration target        : %.4f rad\n", ...
    cfg.systemDynamicsInput.horizonCalibration.targetPitchAngleRad);
fprintf("MCU safety cutoff         : %.4f rad\n", ...
    cfg.mcuSafety.horizonCutoffAngleRad);
fprintf("Later validation stages were not run because they need a measured horizon trigger.\n");
fprintf("\nCheck before retrying:\n");
fprintf("  1. Confirm ESC/motor power and propeller direction.\n");
fprintf("  2. Confirm pitch sign moves toward the configured calibration target.\n");
fprintf("  3. Increase actuator.operatingLimitPercent only if the rig is safe at the higher command.\n");
fprintf("===================================================\n");
end

function systemDynamics = run_system_dynamics(cfg, protocol, horizonTriggerCommand)
systemDynamicsPolicy = AeropendulumSystemDynamicsInputPolicy(horizonTriggerCommand);
systemDynamicsAnalysis = SystemDynamicsAnalysis(systemDynamicsPolicy, cfg, protocol);
systemDynamics = systemDynamicsAnalysis.run();
end

function sampleRateAudit = run_sample_rate_audit(cfg, systemDynamics)
sampleRateAuditAnalysis = SampleRateAudit(cfg, systemDynamics);
sampleRateAudit = sampleRateAuditAnalysis.run();
end

function noiseProfile = run_noise_profile(cfg, protocol, horizonTriggerCommand)
noiseProfileAnalysis = AeropendulumNoiseProfileAnalysis( ...
    cfg, ...
    protocol, ...
    horizonTriggerCommand);
noiseProfile = noiseProfileAnalysis.run();
end

function repeatability = run_repeatability( ...
        cfg, protocol, systemDynamics, horizonTriggerCommand)
repeatabilityPolicy = AeropendulumRepeatabilityPolicy(horizonTriggerCommand);
repeatabilityAnalysis = RepeatabilityAnalysis( ...
    repeatabilityPolicy, ...
    cfg, ...
    protocol, ...
    systemDynamics);
repeatability = repeatabilityAnalysis.run();
end

function outputRange = run_output_range(cfg, protocol, systemDynamics)
outputRangePolicy = AeropendulumOutputRangePolicy();
outputRangeAnalysis = OutputRangeAnalysis( ...
    outputRangePolicy, ...
    cfg, ...
    protocol, ...
    systemDynamics);
outputRange = outputRangeAnalysis.run();
end
