clc;
clear;
close all;

scriptTimer = tic;

try
    scriptRoot = fileparts(mfilename("fullpath"));
    plantRoot = fileparts(fileparts(scriptRoot));
    sysIdRoot = fileparts(fileparts(plantRoot));
    openLoopRoot = fullfile(sysIdRoot, "open_loop");
    resourceRoot = fullfile(openLoopRoot, "resources", "dc_motor");
    configPath = fullfile(plantRoot, "config.json");

    cfg = config.ProjectConfig.build_cfg(configPath);
    protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
        cfg.actuators, ...
        cfg.outputs);

    %% Stage 1: fit the low-order step response used to size later experiments.
    systemDynamics = run_system_dynamics(cfg, protocol);
    save_system_dynamics_cache(resourceRoot, cfg, systemDynamics);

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
    modelFit = run_model_fitting(cfg, identification, richness);
    candidateRows = modelFit.Candidates;
    bestCandidate = modelFit.BestCandidate;
    best_model = modelFit.BestModel;

    %% Stage 6: estimate plant uncertainty across the identified frequency band.
    modelUncertainty = run_linear_model_uncertainty_estimation( ...
        modelFit, ...
        identification);
    worst_case_relative_model_error = modelUncertainty.WorstCaseRelativeError;

    %% Stage 7: tune the linear PIDF controller.
    controller = run_linear_controller_tuning(cfg, modelFit, systemDynamics);
    plant = controller.Plant;
    pidController = controller.PidController;
    loop = controller.Loop;
    controller_tuning_target = controller.TuningTarget;

    %% Stage 8: check mathematical controller robustness.
    controllerRobustness = run_linear_controller_robustness( ...
        cfg, ...
        controller, ...
        modelUncertainty);
    plant_is_stable = controllerRobustness.PlantIsStable;
    plant_has_direct_feedthrough = controllerRobustness.PlantHasDirectFeedthrough;
    nominal_metrics = controllerRobustness.NominalMetrics;
    nominal_is_robust = controllerRobustness.NominalIsRobust;
    model_family_result = controllerRobustness.ModelFamilyResult;
    disk_metrics = controllerRobustness.DiskMetrics;
    controller_is_robust = controllerRobustness.ControllerIsRobust;

    %% Stage 9: check the implemented controller against MCU constraints.
    controllerCodeGenerator = ...
        controller_design.codegen.PidControllerCodeGenerator();
    controllerImplementation = controllerCodeGenerator.prepare_controller_data( ...
        cfg, ...
        controller);
    deploymentReadiness = run_controller_deployment_readiness( ...
        cfg, ...
        controller, ...
        controllerRobustness, ...
        controllerImplementation);
    controller_is_deployment_ready = ...
        deploymentReadiness.ControllerIsDeploymentReady;

    %% Stage 10: generate firmware controller code after readiness passes.
    if ~deploymentReadiness.ControllerIsDeploymentReady
        error("ControllerCodegen:DeploymentReadinessChecksFailed", ...
            "Refusing to generate PID controller code. See deployment readiness summary above.");
    end

    controllerCodegen = run_pid_controller_codegen( ...
        cfg, ...
        controllerCodeGenerator, ...
        controllerImplementation);
    controller_codegen_path = controllerCodegen.Path;
    controller_codegen = controllerCodegen.Data;

    print_script_elapsed_time("DC motor open-loop", scriptTimer, "completed");
catch scriptError
    print_script_elapsed_time("DC motor open-loop", scriptTimer, "failed");
    rethrow(scriptError);
end

function print_script_elapsed_time(scriptName, scriptTimer, completionState)
elapsedSeconds = toc(scriptTimer);
fprintf("\n%s %s in %.2f seconds.\n", ...
    scriptName, ...
    completionState, ...
    elapsedSeconds);
end

function save_system_dynamics_cache(resourceRoot, cfg, systemDynamics)
if ~isfolder(resourceRoot)
    mkdir(resourceRoot);
end

systemDynamicsSignature = build_system_dynamics_signature(cfg);
cachePath = fullfile(resourceRoot, "dc_motor_system_dynamics.mat");
save(cachePath, "systemDynamics", "systemDynamicsSignature");
fprintf("Saved DC motor system dynamics cache: %s\n", cachePath);
end

function signature = build_system_dynamics_signature(cfg)
signature = struct( ...
    "CacheVersion", 1, ...
    "SampleRateHz", cfg.mcu.sampleRateHz, ...
    "ActuatorLowerLimit", config.SignalConfig.primary_input_lower_limit(cfg), ...
    "ActuatorUpperLimit", config.SignalConfig.primary_input_upper_limit(cfg), ...
    "ActuatorUnits", string(config.SignalConfig.primary_input_units(cfg)), ...
    "ActuatorDataType", string(config.SignalConfig.primary_input_data_type(cfg)), ...
    "SystemDynamicsPolicy", "DcMotorSystemDynamicsInputPolicy", ...
    "SystemDynamicsPreStepDurationSeconds", ...
    SystemDynamicsPlanner.DefaultPreStepDurationSeconds, ...
    "SystemDynamicsStepDurationSeconds", ...
    SystemDynamicsPlanner.DefaultStepDurationSeconds);
end

function systemDynamics = run_system_dynamics(cfg, protocol)
planner = SystemDynamicsPlanner( ...
    DcMotorSystemDynamicsInputPolicy(), cfg, protocol);
acquisition = SystemDynamicsAcquisition(cfg, protocol);
analysis = SystemDynamicsAnalysis(cfg);
plan = planner.run();
systemDynamics = analysis.run_candidate(plan, acquisition);
end

function deadzone = run_deadzone(cfg, protocol, systemDynamics)
discovery = DeadzoneDiscovery( ...
    DcMotorDeadzonePolicy(), cfg, protocol, systemDynamics);
deadzone = discovery.run();
end

function identification = run_identification(cfg, protocol, systemDynamics)
identificationPolicy = DcMotorIdentificationPolicy();
identificationDataAcquirer = IdentificationDataAcquirer( ...
    identificationPolicy, ...
    cfg, ...
    protocol, ...
    systemDynamics);
identification = identificationDataAcquirer.run();
end

function richness = run_data_richness(identification, systemDynamics)
richnessAnalysis = DataRichnessAnalysis();
richness = richnessAnalysis.run(identification, systemDynamics);
end

function modelFit = run_model_fitting(cfg, identification, richness)
    modelFitter = model_fitting.LinearModelFitter();
selectionConfig = cfg.identification.modelSelection;
modelSelectionSettings = struct( ...
    "MinimumValidationFitPercent", selectionConfig.minimumValidationFitPercent, ...
    "ValidationEquivalenceStandardErrorMultiplier", ...
        selectionConfig.validationEquivalenceStandardErrorMultiplier, ...
    "ResidualSignificanceLevel", selectionConfig.residualSignificanceLevel, ...
    "ResidualMaximumLagSamples", selectionConfig.residualMaximumLagSamples);
modelFit = modelFitter.run( ...
    identification, ...
    richness, ...
    modelSelectionSettings, ...
    cfg.controller.robustnessRequirements.directFeedthroughTolerance);
end

function controller = run_linear_controller_tuning(cfg, modelFit, systemDynamics)
controllerTuner = controller_design.LinearControllerTuner();
controller = controllerTuner.run(modelFit, systemDynamics, cfg.controller.tuning);
end

function modelUncertainty = run_linear_model_uncertainty_estimation( ...
        modelFit, identification)
modelUncertaintyEstimator = model_fitting.LinearModelUncertaintyEstimator();
modelUncertainty = modelUncertaintyEstimator.run(modelFit, identification);
end

function controllerRobustness = run_linear_controller_robustness( ...
        cfg, controller, modelUncertainty)
robustnessChecker = ...
    controller_design.robustness.LinearControllerRobustnessChecker();
controllerRobustness = robustnessChecker.run( ...
    controller, ...
    cfg.controller.robustnessRequirements, ...
    modelUncertainty);
end

function readiness = run_controller_deployment_readiness( ...
        cfg, controller, controllerRobustness, controllerImplementation)
readinessChecker = controller_design.ControllerDeploymentReadinessChecker();
readiness = readinessChecker.run( ...
    cfg, ...
    controller, ...
    controllerRobustness, ...
    controllerImplementation);
end

function controllerCodegen = run_pid_controller_codegen( ...
        cfg, controllerCodeGenerator, controllerImplementation)
controllerCodegen = controllerCodeGenerator.run(cfg, controllerImplementation);
end
