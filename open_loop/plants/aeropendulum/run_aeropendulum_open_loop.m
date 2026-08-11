clc;
close all;

plantRoot = fileparts(mfilename("fullpath"));
openLoopRoot = fileparts(fileparts(plantRoot));
sysIdRoot = fullfile(openLoopRoot, "sys_id");
addpath(openLoopRoot);
addpath(sysIdRoot);
addpath(plantRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

%% Stage 1: calibrate a safe step command, then fit the low-order step response.
systemDynamics = run_system_dynamics(cfg, protocol);

function systemDynamics = run_system_dynamics(cfg, protocol)
systemDynamicsPolicy = AeropendulumSystemDynamicsInputPolicy();
systemDynamicsAnalysis = SystemDynamicsAnalysis(systemDynamicsPolicy, cfg, protocol);
systemDynamics = systemDynamicsAnalysis.run();
end
