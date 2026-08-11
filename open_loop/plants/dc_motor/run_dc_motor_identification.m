clc;
close all;

plantRoot = fileparts(mfilename("fullpath"));
openLoopRoot = fileparts(fileparts(plantRoot));
addpath(openLoopRoot);
addpath(plantRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);
systemDynamicsPolicy = DcMotorSystemDynamicsInputPolicy();
systemDynamicsAnalysis = SystemDynamicsAnalysis(systemDynamicsPolicy, cfg, protocol);
systemDynamics = systemDynamicsAnalysis.run();
identificationPolicy = DcMotorIdentificationPolicy();
identificationAnalysis = IdentificationAnalysis( ...
    identificationPolicy, ...
    cfg, ...
    protocol, ...
    systemDynamics);
identification = identificationAnalysis.run();
training = identification.Training;
validation = identification.Validation;
extrapolation = identification.Extrapolation;
