classdef NonlinearModelComparison
    % Fit on training, select on validation, then evaluate once on test data.
    methods
        function result = run(~, specifications, training, validation, test)
        previousRandomState = rng;
        restoreRandomState = onCleanup(@() rng(previousRandomState)); %#ok<NASGU>
        rng(0, 'twister');
        candidates = struct('Name', {}, 'Family', {}, 'Model', {}, ...
            'Validation', {}, 'FreeParameterCount', {});
        failures = struct('Name', {}, 'Message', {});
        options = compareOptions('InitialCondition', 'z');
        for index = 1:numel(specifications)
            spec = specifications(index);
            fprintf("Fitting nonlinear candidate: %s\n", spec.Name);
            try
                model = spec.Fit(training);
                metrics = model_fitting.ModelFitMetrics.evaluate_dataset( ...
                    validation, model, options);
                complexity = nparams(model, 'free');
                if ~isscalar(complexity) || ~isfinite(complexity)
                    complexity = Inf;
                end
                candidates(end + 1) = struct('Name', spec.Name, ...
                    'Family', spec.Family, 'Model', model, ...
                    'Validation', metrics, 'FreeParameterCount', complexity); %#ok<AGROW>
            catch exception
                failures(end + 1) = struct('Name', spec.Name, ...
                    'Message', string(exception.message)); %#ok<AGROW>
                fprintf("  Failed: %s\n", exception.message);
            end
        end
        if isempty(candidates)
            error('NonlinearComparison:NoCandidates', ...
                'All nonlinear candidates failed fitting or finite simulation validation.');
        end
        metrics = [candidates.Validation];
        key = [-[metrics.MinimumFitPercent].', ...
            -[metrics.MeanFitPercent].', [candidates.FreeParameterCount].'];
        [~, order] = sortrows(key, [1 2 3]);
        candidates = candidates(order);
        best = candidates(1);
        % Test data never changes the selection or training parameters.
        try
            testMetrics = model_fitting.ModelFitMetrics.evaluate_dataset( ...
                test, best.Model, options);
        catch exception
            testMetrics = model_fitting.ModelFitMetrics.unavailable_dataset_metrics( ...
                exception.message);
        end
        metrics = [candidates.Validation];
        ranking = table(string({candidates.Name}).', string({candidates.Family}).', ...
            [metrics.MinimumFitPercent].', [metrics.MeanFitPercent].', ...
            [candidates.FreeParameterCount].', 'VariableNames', ...
            {'Name', 'Family', 'MinimumValidationFitPercent', ...
            'MeanValidationFitPercent', 'FreeParameters'});
        disp(ranking);
        result = struct('Candidates', candidates, 'Failures', failures, ...
            'Ranking', ranking, 'BestModel', best.Model, ...
            'BestCandidateName', best.Name, 'TestMetrics', testMetrics, ...
            'RandomSeed', 0);
        end
    end
end
