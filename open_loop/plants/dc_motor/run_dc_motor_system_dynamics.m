clc;
close all;

plantRoot = fileparts(mfilename("fullpath"));
openLoopRoot = fileparts(fileparts(plantRoot));
addpath(openLoopRoot);
addpath(plantRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);
inputPolicy = DcMotorSystemDynamicsInputPolicy();
analysis = SystemDynamicsAnalysis(inputPolicy, cfg, protocol);
systemDynamics = analysis.run();
