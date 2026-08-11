clc;
close all;

plantRoot = fileparts(mfilename("fullpath"));
openLoopRoot = fileparts(fileparts(plantRoot));
addpath(openLoopRoot);
addpath(plantRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

%% Stage 1: fit the low-order step response used to size later experiments.
systemDynamics = run_system_dynamics(cfg, protocol);

%% Stage 2: find the DC motor breakaway and hold commands.
deadzone = run_deadzone(cfg, protocol, systemDynamics);

%% Stage 3: acquire training, validation, and extrapolation datasets.
identification = run_identification(cfg, protocol, systemDynamics);
training = identification.Training;
validation = identification.Validation;
extrapolation = identification.Extrapolation;

%% Stage 4: verify dataset richness and discover the model order candidate.
richness = run_data_richness(identification, systemDynamics);
estimated_order = richness.EstimatedOrder;
richness_check_table = richness.CheckTable;
richness_diagnosis_table = richness.DiagnosisTable;

function systemDynamics = run_system_dynamics(cfg, protocol)
systemDynamicsPolicy = DcMotorSystemDynamicsInputPolicy();
systemDynamicsAnalysis = SystemDynamicsAnalysis(systemDynamicsPolicy, cfg, protocol);
systemDynamics = systemDynamicsAnalysis.run();
end

function deadzone = run_deadzone(cfg, protocol, systemDynamics)
deadzonePolicy = DcMotorDeadzonePolicy();
deadzoneAnalysis = DeadzoneAnalysis(deadzonePolicy, cfg, protocol, systemDynamics);
deadzone = deadzoneAnalysis.run();
end

function identification = run_identification(cfg, protocol, systemDynamics)
identificationPolicy = DcMotorIdentificationPolicy();
identificationAnalysis = IdentificationAnalysis( ...
    identificationPolicy, ...
    cfg, ...
    protocol, ...
    systemDynamics);
identification = identificationAnalysis.run();
end

function richness = run_data_richness(identification, systemDynamics)
richnessAnalysis = DataRichnessAnalysis();
richness = richnessAnalysis.run(identification, systemDynamics);
end
