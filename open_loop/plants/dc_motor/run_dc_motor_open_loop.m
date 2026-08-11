clc;
close all;

plantRoot = fileparts(mfilename("fullpath"));
openLoopRoot = fileparts(fileparts(plantRoot));
addpath(openLoopRoot);
addpath(plantRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

systemDynamics = run_system_dynamics(cfg, protocol);
deadzone = run_deadzone(cfg, protocol, systemDynamics);
identification = run_identification(cfg, protocol, systemDynamics);
training = identification.Training;
validation = identification.Validation;
extrapolation = identification.Extrapolation;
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
