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
    dynamicsPlanner = SystemDynamicsPlanner(DcMotorSystemDynamicsInputPolicy(), cfg, protocol);
    dynamicsAcquisition = SystemDynamicsAcquisition(cfg, protocol);
    dynamicsAnalysis = SystemDynamicsAnalysis(cfg);
    dynamicsPlan = dynamicsPlanner.run();
    systemDynamics = dynamicsAnalysis.run_candidate(dynamicsPlan, dynamicsAcquisition);
    save_system_dynamics_cache(resourceRoot, cfg, systemDynamics);

    %% Stage 2: find the DC motor breakaway and hold commands.
    deadzoneDiscovery = DeadzoneDiscovery(DcMotorDeadzonePolicy(), cfg, protocol, systemDynamics, ...
        @acquisition.RunAcquisition.acquire_raw_run);
    deadzone = deadzoneDiscovery.run();

    %% Stage 3: acquire training, validation, and extrapolation datasets.
    identificationAcquirer = IdentificationDataAcquirer( ...
        DcMotorIdentificationPolicy(), cfg, protocol, systemDynamics);
    identification = identificationAcquirer.run();
    training = identification.Training;
    validation = identification.Validation;
    extrapolation = identification.Extrapolation;

    %% Stage 4: verify dataset richness and discover the model order candidate.
    richnessAnalysis = DataRichnessAnalysis();
    richness = richnessAnalysis.run(identification, systemDynamics);
    estimated_order = richness.EstimatedOrder;
    richness_check_table = richness.CheckTable;
    richness_diagnosis_table = richness.DiagnosisTable;
    DataRichnessAnalysis.require_usable(richness);

    %% Stage 5: fit and rank linear model candidates.
    modelFitter = model_fitting.linear.LinearModelFitter();
    selectionConfig = cfg.identification.modelSelection;
    modelSelectionSettings = struct( ...
        "MinimumValidationFitPercent", selectionConfig.minimumValidationFitPercent, ...
        "ResidualSignificanceLevel", selectionConfig.residualSignificanceLevel, ...
        "ResidualMaximumLagSamples", selectionConfig.residualMaximumLagSamples);
    modelFit = modelFitter.run(identification, richness, systemDynamics, modelSelectionSettings, ...
        cfg.controller.robustnessRequirements.directFeedthroughTolerance);
    candidateRows = modelFit.Candidates;
    bestCandidate = modelFit.BestCandidate;
    best_model = modelFit.BestModel;

    %% Stage 6: estimate plant uncertainty across the identified frequency band.
    uncertaintyEstimator = model_fitting.linear.LinearModelUncertaintyEstimator();
    modelUncertainty = uncertaintyEstimator.run(modelFit, identification, ...
        cfg.identification.uncertaintyShapingFilterOrder);
    worst_case_relative_model_error = modelUncertainty.WorstCaseRelativeError;

    %% Stage 7: tune the linear PIDF controller.
    controllerTuner = controller_design.LinearControllerTuner();
    controller = controllerTuner.run(modelFit, systemDynamics, cfg.controller.tuning);
    plant = controller.Plant;
    pidController = controller.PidController;
    loop = controller.Loop;
    controller_tuning_target = controller.TuningTarget;

    %% Stage 8: check mathematical controller robustness.
    robustnessChecker = controller_design.robustness.LinearControllerRobustnessChecker();
    controllerRobustness = robustnessChecker.run( ...
        controller, cfg.controller.robustnessRequirements, modelUncertainty);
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
    readinessChecker = controller_design.ControllerDeploymentReadinessChecker();
    deploymentReadiness = readinessChecker.run( ...
        cfg, controller, controllerRobustness, controllerImplementation);
    controller_is_deployment_ready = false;

    %% Stage 10: generate firmware controller code after readiness passes.
    if ~deploymentReadiness.ControllerIsDeploymentReady
        error("ControllerCodegen:DeploymentReadinessChecksFailed", ...
            "Refusing to generate PID controller code. See deployment readiness summary above.");
    end

    controllerCodegen = controllerCodeGenerator.run(cfg, controllerImplementation);
    controller_codegen_path = controllerCodegen.Path;
    controller_codegen = controllerCodegen.Data;
    generatedCodeVerification=controllerCodegen.Verification;
    deploymentReadiness.Checks(end+1)=struct( ...
        'Name',"generated-code numerical agreement", ...
        'Passed',generatedCodeVerification.Passed, ...
        'Context',"host-compiled firmware API agrees with Simulink during limiting, reversal and recovery");
    deploymentReadiness.ControllerIsDeploymentReady=all([deploymentReadiness.Checks.Passed]);
    controller_is_deployment_ready=deploymentReadiness.ControllerIsDeploymentReady;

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
