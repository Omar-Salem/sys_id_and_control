classdef NonLinearModelFitter
    methods
        function result = run(obj, modelSpecs, identification)
        training = identification.Training;
        validation = identification.Validation;
        extrapolation = identification.Extrapolation;
        nlarxSpecs = modelSpecs.Nlarx;
        greyboxSpecs = modelSpecs.Greybox;

        candidateRows = obj.make_empty_candidate_rows();
        candidateRows = obj.fit_nlarx_candidates( ...
            candidateRows, ...
            nlarxSpecs, ...
            training, ...
            validation, ...
            extrapolation);
        candidateRows = obj.fit_greybox_candidates( ...
            candidateRows, ...
            greyboxSpecs, ...
            training, ...
            validation, ...
            extrapolation);
        candidateRows = obj.sort_candidate_rows(candidateRows);
        bestCandidate = candidateRows(1);

        result = struct( ...
            "Candidates", candidateRows, ...
            "BestCandidate", bestCandidate, ...
            "BestModel", bestCandidate.model, ...
            "ModelSpecs", modelSpecs, ...
            "NlarxSpecs", nlarxSpecs, ...
            "GreyboxSpecs", greyboxSpecs);

        topCandidateCount = min(10, numel(candidateRows));
        obj.print_candidate_table( ...
            "Top nonlinear model candidates", ...
            candidateRows(1:topCandidateCount));
        obj.print_best_family_summary(candidateRows);
        obj.print_model_summary("Selected nonlinear model", bestCandidate);
        obj.plot_selected_model_diagnostics(bestCandidate.model, validation);
        end
    end

    methods (Access = private)
        function candidateRows = fit_nlarx_candidates(obj, ...
                candidateRows, specs, training, validation, extrapolation)
        fprintf("Searching nonlinear ARX models");

        for specIndex = 1:numel(specs)
            spec = specs(specIndex);
            candidateRows = obj.try_add_candidate( ...
                candidateRows, ...
                "nlarx", ...
                spec.Name, ...
                @() nlarx( ...
                    training, ...
                    spec.Regressors, ...
                    spec.OutputFunction, ...
                    spec.Options), ...
                validation, ...
                extrapolation);
            fprintf(".");
        end

        fprintf("\n");
        end

        function candidateRows = fit_greybox_candidates(obj, ...
                candidateRows, specs, training, validation, extrapolation)
        fprintf("Searching nonlinear grey-box models");

        for specIndex = 1:numel(specs)
            spec = specs(specIndex);
            candidateRows = obj.try_add_candidate( ...
                candidateRows, ...
                "idnlgrey", ...
                spec.Name, ...
                @() obj.estimate_greybox_model(training, spec), ...
                validation, ...
                extrapolation);
            fprintf(".");
        end

        fprintf("\n");
        end

        function estimatedModel = estimate_greybox_model(~, training, spec)
        initialModel = idnlgrey( ...
            char(spec.FileName), ...
            spec.Order, ...
            spec.Parameters, ...
            spec.InitialStates, ...
            spec.SampleTimeSeconds, ...
            "Name", ...
            char(spec.Name));
        initialModel.FileArgument = spec.FileArguments;
        initialModel.InputName = training.InputName;
        initialModel.OutputName = training.OutputName;
        initialModel.InputUnit = training.InputUnit;
        initialModel.OutputUnit = training.OutputUnit;
        initialModel.TimeUnit = training.TimeUnit;
        estimatedModel = nlgreyest(training, initialModel, spec.Options);
        end

        function candidateRows = try_add_candidate(obj, candidateRows, ...
                candidateFamily, candidateName, modelFactory, validation, extrapolation)
        try
            candidateModel = modelFactory();
            [validationFit, validationLag] = obj.evaluate_model( ...
                validation, ...
                candidateModel);
            [extrapolationFit, extrapolationLag] = obj.evaluate_model( ...
                extrapolation, ...
                candidateModel);

            candidateRows(end + 1).name = string(candidateName);
            candidateRows(end).family = string(candidateFamily);
            candidateRows(end).model = candidateModel;
            candidateRows(end).validationFit = validationFit;
            candidateRows(end).extrapolationFit = extrapolationFit;
            candidateRows(end).validationLag = validationLag;
            candidateRows(end).extrapolationLag = extrapolationLag;
            candidateRows(end).aic = obj.safe_information_criterion( ...
                candidateModel, ...
                "AIC");
            candidateRows(end).bic = obj.safe_information_criterion( ...
                candidateModel, ...
                "BIC");
            candidateRows(end).score = obj.score_candidate( ...
                validationFit, ...
                extrapolationFit, ...
                validationLag, ...
                extrapolationLag);
        catch exception
            fprintf("Skipped %s %s: %s\n", ...
                candidateFamily, ...
                candidateName, ...
                exception.message);
        end
        end

        function sortedCandidates = sort_candidate_rows(~, candidateRows)
        if isempty(candidateRows)
            error("SYSID:NoNonlinearModelCandidates", ...
                "No nonlinear model candidates were estimated successfully.");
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

        function criterion = safe_information_criterion(~, model, criterionName)
        try
            criterion = aic(model, char(criterionName));
        catch
            criterion = nan;
        end
        end

        function [fit, worstResidualLag] = evaluate_model(obj, data, model)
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

        if isempty(fitValues)
            error("SYSID:NonlinearModelFitNotFinite", ...
                "Nonlinear model validation fit returned no finite fit values.");
        end
        end

        function worstLag = worst_residual_lag1(obj, residualData)
        residualExperiments = obj.extract_output_experiments(residualData);
        worstLag = 0;

        for experimentIndex = 1:numel(residualExperiments)
            residual = obj.as_sample_matrix(residualExperiments{experimentIndex});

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

        function experiments = extract_output_experiments(~, data)
        outputData = data.OutputData;
        if iscell(outputData)
            experiments = outputData(:);
        else
            experiments = {outputData};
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

        function samples = as_sample_matrix(~, samples)
        if isvector(samples)
            samples = samples(:);
        end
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
        fprintf('%34s | %9s | %15s | %18s | %14s | %17s | %10s | %10s | %10s\n', ...
            'Candidate', ...
            'Family', ...
            'Validation Fit', ...
            'Extrapolation Fit', ...
            'Validation Lag', ...
            'Extrapolation Lag', ...
            'AIC', ...
            'BIC', ...
            'Score');
        fprintf('%s\n', repmat('-', 1, 154));
        end

        function print_candidate_row(~, candidate)
        fprintf('%34s | %9s | %14.2f%% | %17.2f%% | %14.4f | %17.4f | %10.2f | %10.2f | %10.2f\n', ...
            candidate.name, ...
            candidate.family, ...
            candidate.validationFit, ...
            candidate.extrapolationFit, ...
            candidate.validationLag, ...
            candidate.extrapolationLag, ...
            candidate.aic, ...
            candidate.bic, ...
            candidate.score);
        end

        function print_best_family_summary(obj, candidateRows)
        familyNames = [candidateRows.family].';
        uniqueFamilyNames = unique(familyNames, "stable");
        bestFamilyCandidates = repmat(candidateRows(1), numel(uniqueFamilyNames), 1);

        for familyIndex = 1:numel(uniqueFamilyNames)
            matchIndex = find(familyNames == uniqueFamilyNames(familyIndex), 1);
            bestFamilyCandidates(familyIndex) = candidateRows(matchIndex);
        end

        obj.print_candidate_table( ...
            "Best nonlinear candidate per family", ...
            bestFamilyCandidates);
        end

        function plot_selected_model_diagnostics(~, bestModel, validation)
        fprintf("Selected nonlinear model diagnostics: plotting figures...\n");

        figure(Name="Selected Nonlinear Plant Validation Compare", NumberTitle="off");
        compare(validation, bestModel);
        grid on;

        figure(Name="Selected Nonlinear Plant Residuals", NumberTitle="off");
        resid(validation, bestModel);
        end

        function candidateRows = make_empty_candidate_rows(~)
        candidateRows = struct( ...
            "name", strings(0, 1), ...
            "family", strings(0, 1), ...
            "model", cell(0, 1), ...
            "validationFit", zeros(0, 1), ...
            "extrapolationFit", zeros(0, 1), ...
            "validationLag", zeros(0, 1), ...
            "extrapolationLag", zeros(0, 1), ...
            "aic", zeros(0, 1), ...
            "bic", zeros(0, 1), ...
            "score", zeros(0, 1));
        end
    end
end
