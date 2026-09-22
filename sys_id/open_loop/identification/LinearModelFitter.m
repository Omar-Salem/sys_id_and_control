classdef LinearModelFitter
    methods
        function result = run(obj, identification, richness)
        training = identification.Training;
        validation = identification.Validation;
        extrapolation = identification.Extrapolation;
        searchSettings = obj.build_search_settings(richness.CandidateOrders);

        candidateRows = obj.search_transfer_function_models( ...
            obj.make_empty_candidate_rows(), ...
            training, ...
            validation, ...
            extrapolation, ...
            searchSettings.PolynomialOrders, ...
            searchSettings.InputDelayCandidates);
        candidateRows = obj.search_arx_models( ...
            candidateRows, ...
            training, ...
            validation, ...
            extrapolation, ...
            searchSettings.PolynomialOrders, ...
            searchSettings.InputDelayCandidates);
        candidateRows = obj.search_state_space_models( ...
            candidateRows, ...
            training, ...
            validation, ...
            extrapolation, ...
            searchSettings.StateSpaceOrders);
        candidateRows = obj.sort_candidate_rows(candidateRows);
        bestCandidate = candidateRows(1);
        result = obj.build_result(candidateRows, bestCandidate, searchSettings);

        topCandidateCount = min(10, numel(candidateRows));
        obj.print_candidate_table("Top model candidates", candidateRows(1:topCandidateCount));
        obj.print_best_family_summary(candidateRows);
        obj.print_model_summary("Selected model", bestCandidate);
        obj.print_experiment_fit_summary(bestCandidate);
        obj.diagnose_validation_runs(bestCandidate, validation);
        obj.plot_selected_model_diagnostics(bestCandidate.model, validation);
        end
    end

    methods (Access = private)
        function searchSettings = build_search_settings(~, modelOrders)
        stateSpaceOrders = modelOrders(:).';
        inputDelayCandidates = 1:6;
        polynomialOrders = 1:max(inputDelayCandidates);
        searchSettings = struct( ...
            "PolynomialOrders", polynomialOrders, ...
            "StateSpaceOrders", stateSpaceOrders, ...
            "MaximumSearchOrder", max(polynomialOrders), ...
            "MaximumStateSpaceOrder", max(stateSpaceOrders), ...
            "InputDelayCandidates", inputDelayCandidates);
        end

        function result = build_result(~, candidateRows, bestCandidate, searchSettings)
        result = struct( ...
            "Candidates", candidateRows, ...
            "BestCandidate", bestCandidate, ...
            "BestModel", bestCandidate.model, ...
            "PolynomialOrders", searchSettings.PolynomialOrders, ...
            "StateSpaceOrders", searchSettings.StateSpaceOrders, ...
            "MaximumSearchOrder", searchSettings.MaximumSearchOrder, ...
            "MaximumStateSpaceOrder", searchSettings.MaximumStateSpaceOrder, ...
            "InputDelayCandidates", searchSettings.InputDelayCandidates);
        end

        function candidateRows = search_transfer_function_models(obj, ...
                candidateRows, training, validation, extrapolation, modelOrders, ...
                inputDelayCandidates)
        if obj.is_multi_channel_data(training)
            fprintf("Skipping transfer-function grid for multi-channel data.\n");
            return
        end

        fprintf("Searching transfer-function models");
        for poleCount = modelOrders
            for zeroCount = 0:(poleCount - 1)
                for inputDelay = inputDelayCandidates
                    candidateName = sprintf( ...
                        "tfest np=%d nz=%d nk=%d", ...
                        poleCount, ...
                        zeroCount, ...
                        inputDelay);
                    candidateRows = obj.try_add_candidate( ...
                        candidateRows, ...
                        candidateName, ...
                        @() tfest( ...
                            training, ...
                            poleCount, ...
                            zeroCount, ...
                            inputDelay, ...
                            "Ts", ...
                            training.Ts{1}), ...
                        validation, ...
                        extrapolation);
                end
            end
            fprintf(".");
        end
        fprintf("\n");
        end

        function candidateRows = search_arx_models(obj, ...
                candidateRows, training, validation, extrapolation, modelOrders, ...
                inputDelayCandidates)
        fprintf("Searching ARX models");
        for outputOrder = modelOrders
            for inputOrder = modelOrders
                for inputDelay = inputDelayCandidates
                    orderSpec = obj.build_arx_order_spec( ...
                        training, ...
                        outputOrder, ...
                        inputOrder, ...
                        inputDelay);
                    candidateName = sprintf( ...
                        "arx na=%d nb=%d nk=%d", ...
                        outputOrder, ...
                        inputOrder, ...
                        inputDelay);
                    candidateRows = obj.try_add_candidate( ...
                        candidateRows, ...
                        candidateName, ...
                        @() arx(training, orderSpec), ...
                        validation, ...
                        extrapolation);
                end
            end
            fprintf(".");
        end
        fprintf("\n");
        end

        function candidateRows = search_state_space_models(obj, ...
                candidateRows, training, validation, extrapolation, modelOrders)
        fprintf("Searching state-space models");
        options = ssestOptions("Display", "off", "EnforceStability", true);
        for modelOrder = modelOrders
            candidateName = sprintf("ssest order=%d", modelOrder);
            candidateRows = obj.try_add_candidate( ...
                candidateRows, ...
                candidateName, ...
                @() ssest(training, modelOrder, "Feedthrough", false, options), ...
                validation, ...
                extrapolation);
            fprintf(".");
        end
        fprintf("\n");
        end

        function candidateRows = make_empty_candidate_rows(~)
        candidateRows = struct( ...
            "name", strings(0, 1), ...
            "model", cell(0, 1), ...
            "validationFit", zeros(0, 1), ...
            "extrapolationFit", zeros(0, 1), ...
            "validationExperimentFits", zeros(0, 1), ...
            "extrapolationExperimentFits", zeros(0, 1), ...
            "validationLag", zeros(0, 1), ...
            "extrapolationLag", zeros(0, 1), ...
            "aic", zeros(0, 1), ...
            "bic", zeros(0, 1), ...
            "score", zeros(0, 1));
        end

        function candidateRows = try_add_candidate(obj, candidateRows, ...
                candidateName, modelFactory, validation, extrapolation)
        try
            candidateModel = modelFactory();
            if obj.has_direct_feedthrough(candidateModel)
                return
            end

            [validationFit, validationLag, validationExperimentFits] = ...
                obj.evaluate_model(validation, candidateModel);
            [extrapolationFit, extrapolationLag, extrapolationExperimentFits] = ...
                obj.evaluate_model(extrapolation, candidateModel);

            candidateRows(end + 1).name = string(candidateName);
            candidateRows(end).model = candidateModel;
            candidateRows(end).validationFit = validationFit;
            candidateRows(end).extrapolationFit = extrapolationFit;
            candidateRows(end).validationExperimentFits = validationExperimentFits(:);
            candidateRows(end).extrapolationExperimentFits = ...
                extrapolationExperimentFits(:);
            candidateRows(end).validationLag = validationLag;
            candidateRows(end).extrapolationLag = extrapolationLag;
            candidateRows(end).aic = aic(candidateModel, "AIC");
            candidateRows(end).bic = aic(candidateModel, "BIC");
            candidateRows(end).score = obj.score_candidate( ...
                validationFit, ...
                extrapolationFit, ...
                validationLag, ...
                extrapolationLag);
        catch exception
            fprintf("Skipped %s: %s\n", candidateName, exception.message);
        end
        end

        function sortedCandidates = sort_candidate_rows(~, candidateRows)
        if isempty(candidateRows)
            error("SYSID:NoModelCandidates", ...
                "No model candidates were estimated successfully.");
        end

        [~, sortIndex] = sort([candidateRows.score], "descend");
        sortedCandidates = candidateRows(sortIndex);
        end

        function score = score_candidate(~, validationFit, extrapolationFit, ...
                validationLag, extrapolationLag)
        worstFit = min(validationFit, extrapolationFit);
        worstLag = max(validationLag, extrapolationLag);
        score = worstFit - 10 * worstLag;
        end

        function print_model_summary(obj, summaryTitle, candidate)
        fprintf("\n%s:\n", char(summaryTitle));
        obj.print_candidate_table_header();
        obj.print_candidate_row(candidate);
        end

        function print_candidate_table(obj, summaryTitle, candidates)
        fprintf("\n%s:\n", char(summaryTitle));
        obj.print_candidate_table_header();

        for candidateIndex = 1:numel(candidates)
            obj.print_candidate_row(candidates(candidateIndex));
        end
        end

        function print_candidate_table_header(~)
        fprintf('%28s | %15s | %18s | %14s | %17s | %10s | %10s | %10s\n', ...
            'Candidate', 'Validation Fit', 'Extrapolation Fit', ...
            'Validation Lag', 'Extrapolation Lag', 'AIC', 'BIC', 'Score');
        fprintf('%s\n', repmat('-', 1, 139));
        end

        function print_candidate_row(~, candidate)
        fprintf('%28s | %14.2f%% | %17.2f%% | %14.4f | %17.4f | %10.2f | %10.2f | %10.2f\n', ...
            candidate.name, ...
            candidate.validationFit, ...
            candidate.extrapolationFit, ...
            candidate.validationLag, ...
            candidate.extrapolationLag, ...
            candidate.aic, ...
            candidate.bic, ...
            candidate.score);
        end

        function print_best_family_summary(obj, candidateRows)
        familyNames = strings(numel(candidateRows), 1);

        for candidateIndex = 1:numel(candidateRows)
            familyNames(candidateIndex) = obj.extract_candidate_family( ...
                candidateRows(candidateIndex).name);
        end

        uniqueFamilyNames = unique(familyNames, "stable");
        bestFamilyCandidates = repmat(candidateRows(1), numel(uniqueFamilyNames), 1);

        for familyIndex = 1:numel(uniqueFamilyNames)
            matchIndex = find(familyNames == uniqueFamilyNames(familyIndex), 1);
            bestFamilyCandidates(familyIndex) = candidateRows(matchIndex);
        end

        obj.print_candidate_table("Best candidate per model family", bestFamilyCandidates);
        end

        function familyName = extract_candidate_family(~, candidateName)
        nameParts = split(string(candidateName));
        familyName = nameParts(1);
        end

        function print_experiment_fit_summary(~, candidate)
        validationFits = candidate.validationExperimentFits(:);
        extrapolationFits = candidate.extrapolationExperimentFits(:);
        experimentCount = max(numel(validationFits), numel(extrapolationFits));
        experiment = (1:experimentCount).';
        validationFit = nan(experimentCount, 1);
        extrapolationFit = nan(experimentCount, 1);
        validationFit(1:numel(validationFits)) = validationFits;
        extrapolationFit(1:numel(extrapolationFits)) = extrapolationFits;

        fitTable = table( ...
            experiment, ...
            validationFit, ...
            extrapolationFit, ...
            'VariableNames', { ...
                'Experiment', ...
                'ValidationFitPercent', ...
                'ExtrapolationFitPercent'});

        fprintf("\nSelected model fit by acquired run: %s\n", ...
            candidate.name);
        disp(fitTable);
        end

        function diagnose_validation_runs(obj, candidate, validation)
        fitValues = candidate.validationExperimentFits(:);
        [~, worstRunIndex] = min(fitValues);
        outputRuns = obj.as_experiment_cells(validation.OutputData);
        inputRuns = obj.as_experiment_cells(validation.InputData);
        runCount = numel(outputRuns);
        run = (1:runCount).';
        fitPercent = fitValues;
        initialOutputMean = zeros(runCount, 1);
        outputMean = zeros(runCount, 1);
        outputStandardDeviation = zeros(runCount, 1);
        inputDifferenceRms = zeros(runCount, 1);
        referenceInput = inputRuns{1};

        for runIndex = 1:runCount
            output = obj.as_sample_matrix(outputRuns{runIndex});
            initialSampleCount = max(1, round(0.05 * size(output, 1)));
            initialOutputMean(runIndex) = mean(output(1:initialSampleCount, 1));
            outputMean(runIndex) = mean(output(:, 1));
            outputStandardDeviation(runIndex) = std(output(:, 1));
            inputDifference = double(inputRuns{runIndex}) - double(referenceInput);
            inputDifferenceRms(runIndex) = sqrt(mean(inputDifference(:).^2));
        end

        diagnosticTable = table( ...
            run, ...
            fitPercent, ...
            initialOutputMean, ...
            outputMean, ...
            outputStandardDeviation, ...
            inputDifferenceRms, ...
            'VariableNames', { ...
                'ValidationRun', ...
                'FitPercent', ...
                'InitialOutputMean', ...
                'OutputMean', ...
                'OutputStandardDeviation', ...
                'InputDifferenceRms'});

        fprintf("\nValidation-run repeatability diagnostics:\n");
        disp(diagnosticTable);
        fprintf("Worst validation run: %.0f (fit %.2f%%).\n", ...
            worstRunIndex, ...
            fitValues(worstRunIndex));

        obj.plot_validation_output_overlay(validation, outputRuns, worstRunIndex);

        worstValidationRun = getexp(validation, worstRunIndex);
        figure(Name="Worst Validation Run Compare", NumberTitle="off");
        compare(worstValidationRun, candidate.model);
        grid on;

        figure(Name="Worst Validation Run Residuals", NumberTitle="off");
        resid(worstValidationRun, candidate.model);
        end

        function plot_validation_output_overlay(obj, validation, outputRuns, worstRunIndex)
        figure(Name="Validation Run Output Repeatability", NumberTitle="off");
        hold on;

        for runIndex = 1:numel(outputRuns)
            output = obj.as_sample_matrix(outputRuns{runIndex});
            timeSeconds = (0:size(output, 1) - 1).' * validation.Ts{runIndex};
            lineWidth = 1;
            if runIndex == worstRunIndex
                lineWidth = 2;
            end
            plot( ...
                timeSeconds, ...
                output(:, 1), ...
                "LineWidth", ...
                lineWidth, ...
                "DisplayName", ...
                sprintf("Validation %02d", runIndex));
        end

        hold off;
        grid on;
        legend("Location", "best");
        xlabel("Time (s)");
        ylabel(validation.OutputName{1});
        title(sprintf( ...
            "Validation Output Repeatability (worst run: %02d)", ...
            worstRunIndex));
        end

        function plot_selected_model_diagnostics(~, bestModel, validation)
        fprintf("Selected model diagnostics: plotting figures...\n");
        plantModel = ss(bestModel);

        figure(Name="Selected Plant Validation Compare", NumberTitle="off");
        compare(validation, bestModel);
        grid on;

        figure(Name="Selected Plant Residuals", NumberTitle="off");
        resid(validation, bestModel);

        figure(Name="Selected Plant Bode Plot", NumberTitle="off");
        bode(plantModel);
        grid on;
        title("Selected Plant Bode Plot");

        figure(Name="Selected Plant Pole-Zero Map", NumberTitle="off");
        pzmap(plantModel);
        grid on;
        title("Selected Plant Pole-Zero Map");

        figure(Name="Selected Plant Nyquist Plot", NumberTitle="off");
        nyquist(plantModel);
        grid on;
        title("Selected Plant Nyquist Plot");
        end

        function [fit, worstResidualLag, fitValues] = evaluate_model(obj, ...
                data, model)
        [~, fitOutput] = compare(data, model);
        fitValues = obj.extract_fit_values(fitOutput);
        fit = min(fitValues);
        residualData = resid(data, model);
        worstResidualLag = obj.worst_residual_lag1(residualData);
        end

        function fitValues = extract_fit_values(~, fitOutput)
        if iscell(fitOutput)
            fitValues = cell2mat(fitOutput(:));
        else
            fitValues = fitOutput(:);
        end

        fitValues = fitValues(isfinite(fitValues));
        if ~isempty(fitValues)
            return
        end

        error("SYSID:EmptyModelFit", ...
            "Model validation returned no finite fit values.");
        end

        function worstLag = worst_residual_lag1(obj, residualData)
        residuals = residualData.OutputData;
        if ~iscell(residuals)
            residuals = {residuals};
        end

        worstLag = 0;

        for experimentIndex = 1:numel(residuals)
            residual = obj.as_sample_matrix(residuals{experimentIndex});
            if size(residual, 1) < 2
                continue
            end

            for outputIndex = 1:size(residual, 2)
                outputResidual = residual(:, outputIndex);
                lag = obj.local_corr( ...
                    outputResidual(1:end - 1), ...
                    outputResidual(2:end));
                worstLag = max(worstLag, abs(lag));
            end
        end
        end

        function correlation = local_corr(~, firstValues, secondValues)
        firstValues = firstValues(:) - mean(firstValues);
        secondValues = secondValues(:) - mean(secondValues);
        denominator = norm(firstValues) * norm(secondValues);
        if denominator <= eps
            correlation = 0;
            return
        end

        correlation = (firstValues.' * secondValues) / denominator;
        end

        function hasDirectFeedthrough = has_direct_feedthrough(~, model)
        directFeedthroughTolerance = 1.0e-9;
        [~, ~, ~, directMatrix] = ssdata(ss(model));
        hasDirectFeedthrough = any(abs(directMatrix(:)) > directFeedthroughTolerance);
        end

        function orderSpec = build_arx_order_spec(~, ...
                data, outputOrder, inputOrder, inputDelay)
        outputCount = numel(data.OutputName);
        inputCount = numel(data.InputName);

        if outputCount == 1 && inputCount == 1
            orderSpec = [outputOrder inputOrder inputDelay];
            return
        end

        outputOrders = outputOrder * ones(outputCount, outputCount);
        inputOrders = inputOrder * ones(outputCount, inputCount);
        inputDelays = inputDelay * ones(outputCount, inputCount);
        orderSpec = [outputOrders inputOrders inputDelays];
        end

        function isMultiChannel = is_multi_channel_data(~, data)
        isMultiChannel = numel(data.InputName) > 1 || numel(data.OutputName) > 1;
        end

        function samples = as_sample_matrix(~, samples)
        if isvector(samples)
            samples = samples(:);
        end
        end

        function experiments = as_experiment_cells(~, samples)
        if iscell(samples)
            experiments = samples;
            return
        end

        experiments = {samples};
        end
    end
end
