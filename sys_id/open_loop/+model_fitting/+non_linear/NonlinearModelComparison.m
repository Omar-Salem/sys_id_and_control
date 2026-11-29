classdef NonlinearModelComparison
    % Fit on training, screen/select on validation, evaluate test only afterward.
    methods
        function result = run(obj, specifications, training, validation, test, settings, options)
        arguments
            obj
            specifications struct
            training
            validation
            test
            settings struct = struct('MinimumValidationFitPercent', 0, 'ResidualMaximumLagSamples', 25)
            options.UseParallel (1, 1) logical = true
            options.Completed (1,1) function_handle = @(index,outcome) []
            options.InitialOutcomes cell = {}
            options.MaximumCandidateSeconds (1,1) double {mustBePositive} = Inf
        end
        validateattributes(settings.MinimumValidationFitPercent, {'numeric'}, {'scalar', 'finite', 'real'});
        validateattributes(settings.ResidualMaximumLagSamples, {'numeric'}, {'scalar', 'integer', 'positive', 'finite'});
        previousRandomState = rng;
        restoreRandomState = onCleanup(@() rng(previousRandomState)); %#ok<NASGU>
        [outcomes, executionMode] = model_fitting.non_linear.NonlinearCandidateExecutor.run( ...
            specifications,training,validation,settings,options.UseParallel, ...
            Completed=options.Completed,InitialOutcomes=options.InitialOutcomes, ...
            MaximumCandidateSeconds=options.MaximumCandidateSeconds);
        result = obj.select(outcomes,validation,test,settings,executionMode);
        end

        function result=search_delays(obj,factory,pending,executeRound,validation,test,settings,maximum)
        searched=cell(0,1);allSpecifications=struct('Name',{},'Family',{},'InputDelaySamples',{},'Fit',{});
        allOutcomes=cell(0,1);searchRound=0;
        while ~isempty(pending)
            searchRound=searchRound+1;
            specifications=factory(pending);
            existing=string({allSpecifications.Name});
            specifications=specifications(~ismember(string({specifications.Name}),existing));
            [outcomes,executionMode]=executeRound(specifications,searchRound);
            allSpecifications=[allSpecifications,specifications]; %#ok<AGROW>
            allOutcomes=[allOutcomes;outcomes(:)]; %#ok<AGROW>
            searched=[searched;pending(:)]; %#ok<AGROW>
            result=obj.select(allOutcomes,validation,[],settings,executionMode,EvaluateTest=false);
            models={result.FamilyFinalists.Model};
            preferred=cellfun(@(model)model.UserData.InputOutputDelaySamples,models,'UniformOutput',false).';
            % Baseline candidates have unused voltage paths fixed at zero.
            searched=[searched;preferred]; %#ok<AGROW>
            pending=model_fitting.InputDelaySearch.refine_channels(searched,preferred,maximum);
        end
        result=obj.select(allOutcomes,validation,test,settings,executionMode);
        result.DelaySearch=struct('Matrices',{searched}, ...
            'SelectedInputOutputSamples',result.BestModel.UserData.InputOutputDelaySamples, ...
            'Source',"Full nonlinear simulation on validation data; held-out tests excluded from search");
        end

        function result = select(~, outcomes, validation, test, settings, executionMode, options)
        arguments
            ~
            outcomes cell
            validation
            test
            settings struct
            executionMode string
            options.EvaluateTest (1,1) logical = true
        end
        validateattributes(settings.MinimumValidationFitPercent, {'numeric'}, {'scalar','finite','real'});
        validateattributes(settings.ResidualMaximumLagSamples, {'numeric'}, {'scalar','integer','positive','finite'});
        previousRandomState = rng;
        restoreRandomState = onCleanup(@() rng(previousRandomState)); %#ok<NASGU>
        candidateSeeds = nan(1,numel(outcomes));
        for index = 1:numel(outcomes)
            if ismember('RandomSeed',fieldnames(outcomes{index}))
                candidateSeeds(index) = outcomes{index}.RandomSeed;
            end
        end
        repeatability = model_fitting.ModelFitMetrics.validation_repeatability(validation);
        margin = 0;
        if repeatability.Available
            margin = repeatability.NormalizedOutputSpread;
        end
        if ismember('ValidationPracticalEquivalenceNrmse', fieldnames(settings))
            margin = settings.ValidationPracticalEquivalenceNrmse;
        end
        validateattributes(margin, {'numeric'}, {'scalar', 'finite', 'nonnegative'});
        candidates = struct('Name', {}, 'Family', {}, 'Model', {}, ...
            'Validation', {}, 'FreeParameterCount', {}, 'ResidualDiagnostics', {});
        rejected = candidates;
        failures = struct('Name', {}, 'Message', {});
        % Retain specification order, regardless of worker completion order.
        for index = 1:numel(outcomes)
            outcome = outcomes{index};
            switch outcome.State
                case {"Accepted","Rejected"}
                    if outcome.Row.Validation.MinimumFitPercent >= settings.MinimumValidationFitPercent
                        candidates(end+1) = outcome.Row; %#ok<AGROW>
                    else
                        rejected(end+1) = outcome.Row; %#ok<AGROW>
                    end
                case "Failed"
                    failures(end+1) = outcome.Failure; %#ok<AGROW>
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
        testMetrics = model_fitting.ModelFitMetrics.unavailable_dataset_metrics("Held out during search.");
        if options.EvaluateTest
            try
                testMetrics = model_fitting.ModelFitMetrics.evaluate_dataset(test, best.Model, compareOptions('InitialCondition','z'));
            catch exception
                testMetrics = model_fitting.ModelFitMetrics.unavailable_dataset_metrics(exception.message);
            end
        end
        metrics = [candidates.Validation];
        ranking = table(string({candidates.Name}).', string({candidates.Family}).', ...
            [metrics.MinimumFitPercent].', [metrics.MeanFitPercent].', ...
            [candidates.FreeParameterCount].', 'VariableNames', ...
            {'Name', 'Family', 'MinimumValidationFitPercent', 'MeanValidationFitPercent', 'FreeParameters'});
        disp(ranking);
        fprintf('Validation mean/worst summarize all acquired runs; each run uses its worst output-channel fit.\n');
        fprintf('Family finalist validation fits by acquired run (%%; validation compare scores, not held-out test scores):\n');
        finalistMetrics = [familyFinalists.Validation];
        validationFits = [finalistMetrics.FitPercentByExperiment].';
        runNames = compose("Run%dFitPercent", 1:size(validationFits, 2));
        disp([table(string({familyFinalists.Name}).', 'VariableNames', {'Candidate'}), ...
            array2table(validationFits, 'VariableNames', cellstr(runNames))]);
        fprintf('Selected nonlinear model: %s\n', best.Name);
        fprintf('  Validation mean/worst %.3f%% / %.3f%%.\n', ...
            best.Validation.MeanFitPercent, best.Validation.MinimumFitPercent);
        if options.EvaluateTest
            fprintf('  Held-out test mean/worst %.3f%% / %.3f%%; excluded from fitting and ranking.\n', ...
                testMetrics.MeanFitPercent, testMetrics.MinimumFitPercent);
            fprintf('  Selected model held-out test fits by acquired run (%%; worst output per run): %s\n', ...
                mat2str(testMetrics.FitPercentByExperiment(:).', 6));
            fprintf('  A compare plot legend shows the selected experiment/output; match its dataset before comparing scores.\n');
        end
        result = struct('Candidates', candidates, 'RejectedCandidates', rejected, 'Failures', failures, ...
            'FamilyFinalists', familyFinalists, 'Ranking', ranking, 'BestCandidate', best, ...
            'BestModel', best.Model, 'BestCandidateName', best.Name, 'TestMetrics', testMetrics, ...
            'ValidationRepeatability', repeatability, 'ValidationPracticalEquivalenceNrmse', margin, ...
            'Settings', settings, 'RandomSeed', 0, ...
            'CandidateRandomSeeds', candidateSeeds, 'ExecutionMode', executionMode);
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
