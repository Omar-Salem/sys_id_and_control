clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
openLoopRoot = fileparts(fileparts(plantRoot));
identificationRoot = fullfile(openLoopRoot, "identification");
validationRoot = fullfile(openLoopRoot, "validation");
classRoot = fullfile(plantRoot, "classes");
addpath(openLoopRoot);
addpath(identificationRoot);
addpath(validationRoot);
addpath(plantRoot);
addpath(classRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

%% Stage 0: use the configured actuator command limit.
commandLimit = configured_command_limit(cfg);

%% Stage 1: fit the low-order step response from bounded candidates.
systemDynamics = run_system_dynamics(cfg, protocol, commandLimit);

%% Stage 2: acquire bounded identification datasets.
identification = run_identification( ...
    cfg, ...
    protocol, ...
    systemDynamics, ...
    commandLimit);
training = identification.Training;
validation = identification.Validation;
extrapolation = identification.Extrapolation;

%% Stage 3: verify dataset richness and discover the model order candidate.
richness = run_data_richness(identification, systemDynamics);
estimated_order = richness.EstimatedOrder;
richness_check_table = richness.CheckTable;
richness_diagnosis_table = richness.DiagnosisTable;

%% Stage 4: fit and rank linear model candidates.
modelFit = run_model_fitting(identification, richness);
candidateRows = modelFit.Candidates;
bestCandidate = modelFit.BestCandidate;
best_model = modelFit.BestModel;

function commandLimit = configured_command_limit(cfg)
commandLimit = core.ActuatorInput.upper_limit(cfg.actuator);
fprintf( ...
    "Aeropendulum command limit: %.0f %s (configured actuator upper limit).\n", ...
    commandLimit, ...
    char(string(cfg.actuator.units)));
end

function systemDynamics = run_system_dynamics(cfg, protocol, commandLimit)
systemDynamicsPolicy = AeropendulumSystemDynamicsInputPolicy(commandLimit);
systemDynamicsAnalysis = SystemDynamicsAnalysis(systemDynamicsPolicy, cfg, protocol);
systemDynamics = systemDynamicsAnalysis.run();
end

function identification = run_identification( ...
        cfg, protocol, systemDynamics, commandLimit)
identificationPolicy = AeropendulumIdentificationPolicy(commandLimit);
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

function modelFit = run_model_fitting(identification, richness)
modelFitter = LinearModelFitter();
modelFit = modelFitter.run(identification, richness);
end
