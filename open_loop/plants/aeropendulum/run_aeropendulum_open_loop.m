clc;
clear;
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

% %% Stage 4: fit nonlinear ARX and grey-box model candidates.
% modelFit = run_nonlinear_model_fitting( ...
%     cfg, ...
%     identification, ...
%     richness, ...
%     systemDynamics);
% candidateRows = modelFit.Candidates;
% bestCandidate = modelFit.BestCandidate;
% best_model = modelFit.BestModel;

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

function nonlinearModelFit = run_nonlinear_model_fitting( ...
        cfg, identification, richness, systemDynamics)
nonlinearModelSpecs = AeropendulumNonLinearModelSpecs.build( ...
    cfg, ...
    identification, ...
    richness, ...
    systemDynamics);
nonlinearModelFitter = NonLinearModelFitter();
nonlinearModelFit = nonlinearModelFitter.run( ...
    nonlinearModelSpecs, ...
    identification);
end
