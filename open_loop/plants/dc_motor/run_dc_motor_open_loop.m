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

%% Stage 5: fit and rank linear model candidates.
modelFit = run_model_fitting(identification, richness);
candidateRows = modelFit.Candidates;
bestCandidate = modelFit.BestCandidate;
best_model = modelFit.BestModel;

%% Stage 6: synthesize and check the PIDF controller.
controllerDesign = run_controller_design(cfg, modelFit);
pidController = controllerDesign.PidController;
loop = controllerDesign.Loop;
nominal_metrics = controllerDesign.NominalMetrics;
nominal_is_robust = controllerDesign.NominalIsRobust;
monte_carlo_result = controllerDesign.MonteCarloResult;
disk_metrics = controllerDesign.DiskMetrics;
controller_is_deployable = controllerDesign.ControllerIsDeployable;
controller_codegen_path = controllerDesign.ControllerCodegenPath;
controller_codegen = controllerDesign.ControllerCodegen;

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

function modelFit = run_model_fitting(identification, richness)
modelFitter = LinearModelFitter();
modelFit = modelFitter.run(identification, richness);
end

function controllerDesign = run_controller_design(cfg, modelFit)
controllerDesigner = LinearControllerDesigner();
controllerDesign = controllerDesigner.run(cfg, modelFit);
end
