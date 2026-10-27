classdef NonlinearModelComparison
    % Fit on training, screen/select on validation, evaluate test only afterward.
    methods
        function result = run(~, specifications, training, validation, test, settings)
        arguments
            ~
            specifications struct
            training
            validation
            test
            settings struct = struct('MinimumValidationFitPercent', 0, 'ResidualMaximumLagSamples', 25)
        end
        validateattributes(settings.MinimumValidationFitPercent, {'numeric'}, {'scalar', 'finite', 'real'});
        validateattributes(settings.ResidualMaximumLagSamples, {'numeric'}, {'scalar', 'integer', 'positive', 'finite'});
        repeatability = model_fitting.ModelFitMetrics.validation_repeatability(validation);
        margin = 0;
        if repeatability.Available
            margin = repeatability.NormalizedOutputSpread;
        end
        if ismember('ValidationPracticalEquivalenceNrmse', fieldnames(settings))
            margin = settings.ValidationPracticalEquivalenceNrmse;
        end
        validateattributes(margin, {'numeric'}, {'scalar', 'finite', 'nonnegative'});
        previousRandomState = rng;
        restoreRandomState = onCleanup(@() rng(previousRandomState)); %#ok<NASGU>
        rng(0, 'twister');
        candidates = struct('Name', {}, 'Family', {}, 'Model', {}, ...
            'Validation', {}, 'FreeParameterCount', {}, 'ResidualDiagnostics', {});
        rejected = candidates;
        failures = struct('Name', {}, 'Message', {});
        options = compareOptions('InitialCondition', 'z');
        for index = 1:numel(specifications)
            spec = specifications(index);
            fprintf('Fitting nonlinear candidate: %s\n', spec.Name);
            try
                model = spec.Fit(training);
                metrics = model_fitting.ModelFitMetrics.evaluate_dataset(validation, model, options);
                complexity = nparams(model, 'free');
                validateattributes(complexity, {'numeric'}, {'scalar', 'finite', 'nonnegative'});
                try
                    residuals = model_fitting.ModelFitMetrics.residual_diagnostics( ...
                        validation, model, settings.ResidualMaximumLagSamples);
                catch residualError
                    residuals = model_fitting.ModelFitMetrics.unavailable_residual_diagnostics(residualError.message);
                end
                row = struct('Name', spec.Name, 'Family', spec.Family, 'Model', model, ...
                    'Validation', metrics, 'FreeParameterCount', complexity, 'ResidualDiagnostics', residuals);
                if metrics.MinimumFitPercent < settings.MinimumValidationFitPercent
                    rejected(end+1) = row; %#ok<AGROW>
                    fprintf('  Rejected: worst validation fit %.2f%% is below %.2f%%.\n', ...
                        metrics.MinimumFitPercent, settings.MinimumValidationFitPercent);
                else
                    candidates(end+1) = row; %#ok<AGROW>
                end
            catch exception
                failures(end+1) = struct('Name', spec.Name, 'Message', string(exception.message)); %#ok<AGROW>
                fprintf('  Failed: %s\n', exception.message);
            end
        end
        if isempty(candidates)
            if ~isempty(rejected)
                error('NonlinearComparison:NoCandidatesPassedScreening', ...
                    'No nonlinear candidate met the worst-run validation baseline of %.2f%%.', settings.MinimumValidationFitPercent);
            end
            error('NonlinearComparison:NoCandidates', 'All nonlinear candidates failed fitting or finite validation.');
        end
        finalists = zeros(0, 1);
        for family = unique(string({candidates.Family}), 'stable')
            indices = find(string({candidates.Family}) == family);
            ranked = rank_candidates(candidates, indices, margin);
            finalists(end+1, 1) = ranked(1); %#ok<AGROW>
        end
        ranked = rank_candidates(candidates, finalists, margin);
        familyFinalists = candidates(ranked);
        remaining = setdiff(1:numel(candidates), ranked, 'stable');
        candidates = candidates([ranked(:).' remaining(:).']);
        best = familyFinalists(1);
        try
            testMetrics = model_fitting.ModelFitMetrics.evaluate_dataset(test, best.Model, options);
        catch exception
            testMetrics = model_fitting.ModelFitMetrics.unavailable_dataset_metrics(exception.message);
        end
        metrics = [candidates.Validation];
        ranking = table(string({candidates.Name}).', string({candidates.Family}).', ...
            [metrics.MinimumFitPercent].', [metrics.MeanFitPercent].', ...
            [candidates.FreeParameterCount].', 'VariableNames', ...
            {'Name', 'Family', 'MinimumValidationFitPercent', 'MeanValidationFitPercent', 'FreeParameters'});
        disp(ranking);
        result = struct('Candidates', candidates, 'RejectedCandidates', rejected, 'Failures', failures, ...
            'FamilyFinalists', familyFinalists, 'Ranking', ranking, 'BestCandidate', best, ...
            'BestModel', best.Model, 'BestCandidateName', best.Name, 'TestMetrics', testMetrics, ...
            'ValidationRepeatability', repeatability, 'ValidationPracticalEquivalenceNrmse', margin, ...
            'Settings', settings, 'RandomSeed', 0);
        end
    end
end

function ranked = rank_candidates(candidates, indices, margin)
rows = candidates(indices);
metrics = [rows.Validation];
equivalent = model_fitting.ModelFitMetrics.practical_equivalence({metrics.NrmseByExperiment}, margin);
residuals = [rows.ResidualDiagnostics];
loss = [metrics.MeanNrmse].';
tier = loss;
tier(equivalent) = 0;
key = [~equivalent, tier, ~[residuals.Available].', [rows.FreeParameterCount].', loss, ...
    [residuals.MaximumAutocorrelation].', [residuals.MaximumInputResidualCrossCorrelation].', ...
    [residuals.MaximumNormalizedResidualBias].'];
[~, order] = sortrows(key);
ranked = indices(order);
end
