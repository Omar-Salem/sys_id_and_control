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

%% Stage 0: calibrate the pitch horizon trigger command.
horizonTriggerCommand = run_horizon_calibration(cfg, protocol);

%% Stage 1: fit the low-order step response from horizon-bounded candidates.
systemDynamics = run_system_dynamics(cfg, protocol, horizonTriggerCommand);

%% Stage 2: acquire horizon-bounded identification datasets.
identification = run_identification( ...
    cfg, ...
    protocol, ...
    systemDynamics, ...
    horizonTriggerCommand);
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

function identification = run_identification( ...
        cfg, protocol, systemDynamics, horizonTriggerCommand)
identificationPolicy = AeropendulumIdentificationPolicy(horizonTriggerCommand);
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
