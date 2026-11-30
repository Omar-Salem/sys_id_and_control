classdef LinearIdentificationWorkflow
    % Existing linear identification and PID implementation for plant policies.
    properties (SetAccess=private)
        ProbePolicy
        PolicyFactory
        ValidationResultVariable
    end
    properties (Constant)
        ControlImplemented = true
    end
    methods
        function obj = LinearIdentificationWorkflow(probePolicy,policyFactory,validationResultVariable)
        obj.ProbePolicy = probePolicy;
        obj.PolicyFactory = policyFactory;
        obj.ValidationResultVariable = validationResultVariable;
        end

        function fields = characterize(obj,state,io)
        cfg = state.cfg; protocol = state.protocol;
        planner = SystemDynamicsPlanner(obj.ProbePolicy.SystemDynamicsInput,cfg,protocol);
        acquirer = SystemDynamicsAcquisition(cfg,protocol,io.Acquire);
        probeDataset = acquirer.run_candidate(planner.run(),1);
        io.Save(struct('probeDataset',probeDataset));
        analysis = SystemDynamicsAnalysis(cfg,@(dataset) obj.ProbePolicy.Fitter(cfg,dataset));
        systemDynamics = analysis.run(probeDataset);
        io.Save(struct('systemDynamics',systemDynamics));
        identificationPolicy = obj.PolicyFactory(systemDynamics);
        deadzonePolicy = identificationPolicy.deadzone_policy();
        deadzone = DeadzoneDiscovery(deadzonePolicy, ...
            cfg,protocol,systemDynamics,io.Acquire).run();
        io.Save(struct('deadzone',deadzone));
        frictionVerification = deadzonePolicy.verify_implementation(cfg,deadzone);
        io.Save(struct('frictionVerification',frictionVerification));
        deadzonePolicy.export_parameters(cfg,deadzone);
        fields = struct('probeDataset',probeDataset,'systemDynamics',systemDynamics, ...
            'deadzone',deadzone,'frictionVerification',frictionVerification);
        end

        function fields = acquire(obj,state,io)
        cfg = state.cfg; protocol = state.protocol;
        policy = obj.PolicyFactory(state.systemDynamics);
        identificationAcquirer = IdentificationDataAcquirer( ...
            policy, cfg, protocol, state.systemDynamics,io.Acquire);
        identification = policy.prepare_identification(identificationAcquirer.run());
        fields = struct('identification',identification);
        end

        function fields = richness(obj,state,io)
        policy = obj.PolicyFactory(state.systemDynamics);
        richnessAnalysis = DataRichnessAnalysis();
        richness = richnessAnalysis.run(state.identification, @(training) policy.discover_order(training));
        io.Save(struct('richness',richness));
        DataRichnessAnalysis.require_usable(richness);

        fields = struct('richness',richness);
        end

        function fields = fit(obj,state,io)
        cfg = state.cfg;
        policy = obj.PolicyFactory(state.systemDynamics);
        modelFitter = model_fitting.linear.LinearModelFitter(policy);
        selectionConfig = cfg.identification.modelSelection;
        modelSelectionSettings = struct( ...
            "MinimumValidationFitPercent", selectionConfig.minimumValidationFitPercent, ...
            "ResidualSignificanceLevel", selectionConfig.residualSignificanceLevel, ...
            "ResidualMaximumLagSamples", selectionConfig.residualMaximumLagSamples);
        modelFit = modelFitter.run(state.identification, state.richness, state.systemDynamics, modelSelectionSettings, ...
            cfg.controller.robustnessRequirements.directFeedthroughTolerance);
        io.Save(struct('modelFit',modelFit));

        fields = struct('modelFit',modelFit);
        end

        function fields = control(obj,state,io)
        cfg = state.cfg;
        policy = obj.PolicyFactory(state.systemDynamics);
        uncertaintyEstimator = model_fitting.linear.LinearModelUncertaintyEstimator();
        modelUncertainty = uncertaintyEstimator.run(state.modelFit, state.identification, ...
            cfg.identification.uncertaintyShapingFilterOrder);

        io.Save(struct('modelUncertainty',modelUncertainty));
        %% Stage 7: tune the linear PIDF controller.
        controllerTuner = controller_design.LinearControllerTuner();
        tuningTarget = policy.controller_target(state.systemDynamics, cfg.controller.tuning);
        controller = controllerTuner.run(state.modelFit, tuningTarget);

        io.Save(struct('controller',controller));
        %% Stage 8: check mathematical controller robustness.
        robustnessChecker = controller_design.robustness.LinearControllerRobustnessChecker();
        controllerRobustness = robustnessChecker.run( ...
            controller, cfg.controller.robustnessRequirements, modelUncertainty, ...
            @(model) policy.assess_model(model));

        io.Save(struct('controllerRobustness',controllerRobustness));
        %% Stage 9: check the implemented controller against MCU constraints.
        controllerCodeGenerator = ...
            controller_design.codegen.PidControllerCodeGenerator();
        controllerImplementation = controllerCodeGenerator.prepare_controller_data( ...
            cfg, ...
            controller);
        readinessChecker = controller_design.ControllerDeploymentReadinessChecker();
        deploymentReadiness = readinessChecker.run( ...
            cfg, controller, controllerRobustness, controllerImplementation);
        deploymentReadiness.Checks(end+1) = struct('Name',"measured motor friction implementation", ...
            'Passed',state.frictionVerification.Passed, ...
            'Context',"firmware kernel replay preserves filtered motion, direction and actuator bounds on recorded discovery data");
        deploymentReadiness.ControllerIsDeploymentReady = all([deploymentReadiness.Checks.Passed]);

        io.Save(struct('controllerImplementation',controllerImplementation,'deploymentReadiness',deploymentReadiness));
        %% Stage 10: generate firmware controller code after readiness passes.
        if ~deploymentReadiness.ControllerIsDeploymentReady
            error("ControllerCodegen:DeploymentReadinessChecksFailed", ...
                "Refusing to generate PID controller code. See deployment readiness summary above.");
        end

        controllerCodegen = controllerCodeGenerator.run(cfg, controllerImplementation);
        generatedCodeVerification=controllerCodegen.Verification;
        deploymentReadiness.Checks(end+1)=struct( ...
            'Name',"generated-code numerical agreement", ...
            'Passed',generatedCodeVerification.Passed, ...
            'Context',"host-compiled firmware API agrees with Simulink during limiting, reversal and recovery");
        deploymentReadiness.ControllerIsDeploymentReady=all([deploymentReadiness.Checks.Passed]);

        fields = struct('modelUncertainty',modelUncertainty,'controller',controller, ...
            'controllerRobustness',controllerRobustness,'controllerImplementation',controllerImplementation, ...
            'deploymentReadiness',deploymentReadiness,'controllerCodegen',controllerCodegen, ...
            'ControllerIsDeploymentReady',deploymentReadiness.ControllerIsDeploymentReady);
        end
    end
end
