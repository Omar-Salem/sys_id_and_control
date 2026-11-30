clear; clc; close all;
plantRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, 'config.json'));
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
dataRoot = fullfile(plantRoot, 'data');
if ~isfolder(dataRoot), mkdir(dataRoot); end
path = fullfile(dataRoot, 'dc_motor_position_open_loop.mat');
planner = SystemDynamicsPlanner(@DcMotorPositionPolicy.probe_plan, cfg, protocol);
acquirer = SystemDynamicsAcquisition(cfg, protocol);
analysis = SystemDynamicsAnalysis(cfg, @(dataset) DcMotorPositionPolicy.fit_probe(cfg, dataset));
probeDataset = acquirer.run_candidate(planner.run(), 1);
save(path, 'cfg', 'protocol', 'probeDataset');
systemDynamics = analysis.run(probeDataset);
policy = DcMotorPositionPolicy(systemDynamics);
result = run_linear_identification(cfg, protocol, systemDynamics, policy, path);
result.validationSavedAt = datetime('now', 'TimeZone', 'UTC');
save(path, '-struct', 'result');
fprintf('Saved position hardware identification: %s\n', path);
