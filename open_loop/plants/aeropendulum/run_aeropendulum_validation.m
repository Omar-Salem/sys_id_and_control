clc;
close all;

plantRoot = fileparts(mfilename("fullpath"));
openLoopRoot = fileparts(fileparts(plantRoot));
sysIdRoot = fullfile(openLoopRoot, "sys_id");
sysValidationRoot = fullfile(openLoopRoot, "sys_validation");
addpath(openLoopRoot);
addpath(sysIdRoot);
addpath(sysValidationRoot);
addpath(plantRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

%% Stage 1: calibrate the pitch horizon trigger command.
horizonTriggerCommand = run_horizon_calibration(cfg, protocol);

%% Stage 2: fit the low-order dynamics from horizon-bounded step candidates.
systemDynamics = run_system_dynamics(cfg, protocol, horizonTriggerCommand);

%% Stage 3: audit repeatability under a horizon-bounded dynamic command.
repeatability = run_repeatability( ...
    cfg, ...
    protocol, ...
    systemDynamics, ...
    horizonTriggerCommand);

%% Stage 4: map output range until the pitch-angle stop threshold is reached.
outputRange = run_output_range(cfg, protocol, systemDynamics);

function horizonTriggerCommand = run_horizon_calibration(cfg, protocol)
baselineCommand = cfg.actuator.lowerLimit;
calibrator = AeropendulumHorizonCalibrator(cfg, protocol);
horizonTriggerCommand = calibrator.run(baselineCommand);
end

function systemDynamics = run_system_dynamics(cfg, protocol, horizonTriggerCommand)
systemDynamicsPolicy = AeropendulumSystemDynamicsInputPolicy(horizonTriggerCommand);
systemDynamicsAnalysis = SystemDynamicsAnalysis(systemDynamicsPolicy, cfg, protocol);
systemDynamics = systemDynamicsAnalysis.run();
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
