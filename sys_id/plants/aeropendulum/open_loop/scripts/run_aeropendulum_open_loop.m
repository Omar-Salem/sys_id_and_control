clc;
clear;
close all;
setup_sys_id_paths;

scriptTimer = tic;

try
    scriptRoot = fileparts(mfilename("fullpath"));
    plantRoot = fileparts(fileparts(scriptRoot));
    configPath = fullfile(plantRoot, "config.json");

    cfg = config.ProjectConfig.build_cfg(configPath);
    protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
        cfg.actuators, ...
        cfg.outputs);
    restGuard = AeropendulumRestGuard();
    readFromRest = @(runCfg, runProtocol, input, runName) ...
        restGuard.acquire(runCfg, runProtocol, input, runName);
    settings = cfg.identification.modelSelection;
    % Validate search settings and available estimator interfaces before hardware use.
    preflightNormalization = struct('MotorOffCommandUs',0, ...
        'CommandSpanUs',diff(signals.ActuatorInput.configured_input_limits(cfg.actuators)));
    AeropendulumModelFitting.candidates(1, settings, 0, preflightNormalization);
    stepCommandUs = 1130;
    outputDirectory = fullfile(plantRoot, "data");
    if ~isfolder(outputDirectory)
        mkdir(outputDirectory);
    end
    outputPath = fullfile(outputDirectory, "aeropendulum_open_loop.mat");
    save(outputPath, "cfg", "settings", "stepCommandUs");

    %% Stage 1: fit powered plant dynamics from the fixed step.
    dynamicsPlanner = SystemDynamicsPlanner( ...
        stepCommandUs, cfg, protocol);
    dynamicsPlan = dynamicsPlanner.run();
    dynamicsAcquisition = SystemDynamicsAcquisition(cfg, protocol, readFromRest);
    stepDataset = dynamicsAcquisition.run_candidate(dynamicsPlan, 1);
    baselineAngleRadians = restGuard.BaselineAngleRadians;
    save(outputPath, "stepDataset", "baselineAngleRadians", "-append");
    dynamicsAnalysis = SystemDynamicsAnalysis(cfg, SopdtStepResponseFitter());
    systemDynamics = dynamicsAnalysis.run(stepDataset);
    save(outputPath, "systemDynamics", "-append");

    %% Stage 2: discover deadzone and map equilibria in one capture.
    restGuard.wait(cfg,protocol);
    equilibriumMapPath = fullfile(outputDirectory,"aeropendulum_equilibrium_map_"+ ...
        string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".mat");
    equilibriumMap = AeropendulumEquilibriumMap.run(cfg,protocol,systemDynamics,equilibriumMapPath);
    equilibriumEvidence = load(equilibriumMapPath,'rawRun','plan');
    equilibriumEvidence.Result = equilibriumMap;
    save(outputPath,'equilibriumMap','equilibriumMapPath','-append');
    refinementPath=replace(equilibriumMapPath,'.mat','_refinement.mat');
    equilibriumEvidence=AeropendulumEquilibriumMap.refine( ...
        cfg,protocol,systemDynamics,equilibriumEvidence,refinementPath);
    equilibriumMap=equilibriumEvidence.Result;
    deadzone = equilibriumMap.Deadzone;
    save(outputPath,'deadzone','equilibriumMap','equilibriumMapPath','refinementPath','-append');
    assert(deadzone.Confirmed,'AeropendulumDeadzone:NotFound', ...
        'The combined sweep did not establish a deadzone with a stable hanging reference. Review the saved capture.');

    %% Stage 3: acquire mapped identification experiments.
    identificationAcquirer = AeropendulumIdentificationAcquirer( ...
        cfg, protocol, equilibriumEvidence, systemDynamics, readFromRest);
    identification = identificationAcquirer.run(outputPath);
    training = identification.Training;
    validation = identification.Validation;
    test = identification.Test;
    coverage = identification.Coverage;
    save(outputPath, "identification", "-append");

    %% Stage 4: verify dataset richness and discover the model order candidate.
    richnessAnalysis = DataRichnessAnalysis();
    richnessIdentification = AeropendulumIdentificationAcquirer.richness_data(identification);
    fprintf('Richness checks use excitation only; motor-off baseline, preparation and calibration ramp are excluded.\n');
    richness = richnessAnalysis.run(richnessIdentification, systemDynamics);
    richness_check_table = richness.CheckTable;
    richness_diagnosis_table = richness.DiagnosisTable;
    save(outputPath, "richness", "-append");
    DataRichnessAnalysis.require_usable(richness);
    estimated_order = richness.EstimatedOrder;

    %% Stage 5: fit and rank nonlinear model candidates.
    [modelFit, modelData] = AeropendulumModelFitting.run( ...
        cfg, systemDynamics, identification, richness, settings);
    candidateRows = modelFit.Candidates;
    bestCandidate = modelFit.BestCandidate;
    best_model = modelFit.BestModel;
    save(outputPath, "best_model", "modelData", "modelFit", "-append");

    % Plot independent test diagnostics for the selected model without refitting.
    comparisonOptions = compareOptions("InitialCondition", "z");
    [prediction, testFit] = compare(test, best_model, comparisonOptions);
    save(outputPath, "prediction", "testFit", "-append");
    figure("Name", "Aeropendulum nonlinear test response");
    compare(test, best_model, comparisonOptions);
    figure("Name", "Aeropendulum nonlinear test residuals");
    resid(test, best_model);

    %% Stage 6: estimate plant uncertainty across the identified frequency band.
    uncertaintyEstimator = model_fitting.NonlinearModelUncertaintyEstimator();
    modelUncertainty = uncertaintyEstimator.run(modelFit, identification);
    worst_case_relative_model_error = modelUncertainty.WorstCaseRelativeError;
    save(outputPath, "modelUncertainty", "worst_case_relative_model_error", "-append");

    %% Stages 7-10: compare nonlinear controllers, check robustness/readiness, generate.
    controllerDesign = aeropendulum_control.design( ...
        cfg, modelFit, modelUncertainty, identification, fullfile(outputDirectory,'controller_design'));
    controller_is_robust = controllerDesign.ControllerIsRobust;
    controller_is_deployment_ready = controllerDesign.ControllerIsDeploymentReady;
    save(outputPath,'controllerDesign','controller_is_robust','controller_is_deployment_ready','-append');

    fprintf("Saved nonlinear model and measured coverage to %s\n", outputPath);
    print_script_elapsed_time("Aeropendulum open-loop", scriptTimer, "completed");
catch scriptError
    print_script_elapsed_time("Aeropendulum open-loop", scriptTimer, "failed");
    rethrow(scriptError);
end


function print_script_elapsed_time(scriptName, scriptTimer, completionState)
elapsedSeconds = toc(scriptTimer);
fprintf("\n%s %s in %.2f seconds.\n", ...
    scriptName, ...
    completionState, ...
    elapsedSeconds);
end
