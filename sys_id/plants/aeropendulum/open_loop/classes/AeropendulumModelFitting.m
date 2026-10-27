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
        modelInitializer = AeropendulumModelInitializer();
        initialModel = modelInitializer.run(cfg, systemDynamics, modelData, training);
        firstTrainingExperiment = getexp(training,1);
        delaySampleTimeSeconds = firstTrainingExperiment.Ts;
        delaySamples = model_fitting.InputDelaySearch.from_dynamics( ...
            systemDynamics, delaySampleTimeSeconds);
        fprintf('Delay search: step %.4f s; %.0f%% CI %.4f to %.4f s; sample delays %d to %d (%d candidates per structure).\n', ...
            systemDynamics.InputDelay, 100*systemDynamics.ConfidenceLevel, ...
            systemDynamics.InputDelayLowerConfidence, systemDynamics.InputDelayUpperConfidence, ...
            delaySamples(1), delaySamples(end), numel(delaySamples));
        specifications = AeropendulumModelInitializer.candidates(initialModel, richness.CandidateOrders, settings, delaySamples, modelData);

        modelFitter = model_fitting.NonlinearModelComparison();
        selectionSettings = struct('MinimumValidationFitPercent', settings.minimumValidationFitPercent, ...
            'ResidualMaximumLagSamples', settings.residualMaximumLagSamples);
        modelFit = modelFitter.run(specifications, training, validation, test, selectionSettings, ...
            UseParallel=settings.useParallel);
        modelFit.DelaySearch = struct('Samples',delaySamples, 'SampleTimeSeconds',delaySampleTimeSeconds, ...
            'StepDelaySeconds',systemDynamics.InputDelay, 'ConfidenceLevel',systemDynamics.ConfidenceLevel, ...
            'LowerConfidenceSeconds',systemDynamics.InputDelayLowerConfidence, ...
            'UpperConfidenceSeconds',systemDynamics.InputDelayUpperConfidence);
        end
    end
end
