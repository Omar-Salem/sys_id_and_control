classdef AeropendulumModelFitting
    % Fit saved operational datasets without acquisition or firmware access.
    methods (Static)
        function [modelFit, modelData] = run(cfg, systemDynamics, identification, richness, settings)
        DataRichnessAnalysis.require_usable(richness);
        training = identification.Training;
        validation = identification.Validation;
        test = identification.Test;
        modelData = struct("MotorOffCommandUs", 0, ...
            "CommandSpanUs", diff(identification.CommandLimits));
        % Static thrust-map candidates: uncomment together with their factory blocks.
        % plantRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
        % mapPath = fullfile(fileparts(plantRoot),'thrust_stand','static_thrust_map.mat');
        % modelData.ThrustMap = AeropendulumThrustMapModel.load(mapPath, ...
        %     identification.Coordinates.InputOffsetUs,{training,validation,test});
        modelInitializer = AeropendulumModelInitializer();
        initialModel = modelInitializer.run(cfg, systemDynamics, modelData, training);
        % modelData.ThrustMapInitialModel = AeropendulumThrustMapModel.initialize( ...
        %     initialModel,modelData.ThrustMap,training);
        trainingSnapshot = struct('identification',identification,'systemDynamics',systemDynamics);
        [equilibriumModel,equilibriumCalibration] = AeropendulumEquilibriumOde.fixed_model( ...
            trainingSnapshot,initialModel,modelData);
        modelData.EquilibriumCalibration = equilibriumCalibration;
        firstTrainingExperiment = getexp(training,1);
        delaySampleTimeSeconds = firstTrainingExperiment.Ts;
        delaySamples = model_fitting.InputDelaySearch.from_dynamics( ...
            systemDynamics, delaySampleTimeSeconds);
        fprintf('Delay search: step %.4f s; %.0f%% CI %.4f to %.4f s; sample delays %s (%d candidates per structure).\n', ...
            systemDynamics.InputDelay, 100*systemDynamics.ConfidenceLevel, ...
            systemDynamics.InputDelayLowerConfidence, systemDynamics.InputDelayUpperConfidence, ...
            mat2str(delaySamples), numel(delaySamples));
        specifications = AeropendulumModelInitializer.candidates(initialModel, richness.CandidateOrders, settings, delaySamples, modelData, equilibriumModel);

        modelFitter = model_fitting.NonlinearModelComparison();
        selectionSettings = struct('MinimumValidationFitPercent', settings.minimumValidationFitPercent, ...
            'ResidualMaximumLagSamples', settings.residualMaximumLagSamples);
        limit=300;
        if ismember('maximumCandidateSeconds',fieldnames(settings))
            limit=settings.maximumCandidateSeconds;
        end
        plantRoot=fileparts(fileparts(fileparts(mfilename('fullpath'))));
        checkpointPath=fullfile(plantRoot,'data','aeropendulum_candidate_checkpoint.mat');
        signature=struct('Training',training,'Validation',validation,'Config',cfg, ...
            'Dynamics',systemDynamics,'ModelData',modelData,'Settings',settings,'Names',string({specifications.Name}), ...
            'Sources',{AeropendulumFitCheckpoint.fitting_sources()});
        checkpoint=AeropendulumFitCheckpoint(checkpointPath,signature,numel(specifications));
        fprintf('Per-candidate runtime limit: %.0f s; checkpoint: %s\n',limit,checkpointPath);
        modelFit = modelFitter.run(specifications, training, validation, test, selectionSettings, ...
            UseParallel=settings.useParallel,MaximumCandidateSeconds=limit, ...
            InitialOutcomes=checkpoint.Outcomes,Completed=@(index,outcome) checkpoint.completed(index,outcome));
        modelFit.DelaySearch = struct('Samples',delaySamples, 'SampleTimeSeconds',delaySampleTimeSeconds, ...
            'StepDelaySeconds',systemDynamics.InputDelay, 'ConfidenceLevel',systemDynamics.ConfidenceLevel, ...
            'LowerConfidenceSeconds',systemDynamics.InputDelayLowerConfidence, ...
            'UpperConfidenceSeconds',systemDynamics.InputDelayUpperConfidence);
        end
    end
end
