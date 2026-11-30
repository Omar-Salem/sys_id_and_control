classdef LinearModelSelector
    properties (Access = private)
        AssessModel
    end

    methods
        function obj = LinearModelSelector(assessModel)
        arguments
            assessModel (1,1) function_handle
        end
        obj.AssessModel = assessModel;
        end

        function selection = select(obj, candidateRows, settings, ...
                directFeedthroughTolerance, retainScreening)
        model_fitting.linear.LinearModelSelector.validate_settings( ...
            settings, directFeedthroughTolerance);
        if isempty(candidateRows)
            error("SYSID:NoModelCandidates", ...
                "No linear model candidates were estimated successfully.");
        end

        candidateRows = model_fitting.linear.LinearModelSelector.initialize_selection(candidateRows);
        candidateRows = model_fitting.linear.LinearModelSelector.screen_candidates( ...
            candidateRows, settings, directFeedthroughTolerance, obj.AssessModel);
        candidateRows = model_fitting.linear.LinearModelSelector.apply_residual_significance( ...
            candidateRows, settings);
        retainScreening(candidateRows);
        eligibleIndices = find([candidateRows.screenStatus] == "PASS");
        if isempty(eligibleIndices)
            error("SYSID:NoLinearCandidatesPassedScreening", ...
                "No linear model passed the plant-policy structure, feedthrough, and validation-baseline screens.");
        end

        candidateRows = model_fitting.linear.LinearModelSelector.select_family_finalists( ...
            candidateRows, eligibleIndices, settings);
        finalistIndices = find([candidateRows.familyFinalist]);
        candidateRows = model_fitting.linear.LinearModelSelector.rank_family_finalists( ...
            candidateRows, finalistIndices, settings);
        finalistIndices = find(isfinite([candidateRows.selectionRank]));
        [~, rankOrder] = sort([candidateRows(finalistIndices).selectionRank]);
        finalistIndices = finalistIndices(rankOrder);

        selection = struct( ...
            "Candidates", candidateRows, ...
            "FamilyFinalists", candidateRows(finalistIndices), ...
            "BestCandidate", candidateRows(finalistIndices(1)), ...
            "ResidualAdequacy", model_fitting.linear.LinearModelSelector.assess_residual_adequacy( ...
                candidateRows(finalistIndices(1)).ResidualDiagnostics), ...
            "SelectedValidationPracticalEquivalenceMargin", ...
                candidateRows(finalistIndices(1)).GlobalValidationPracticalEquivalenceMargin, ...
            "FamilywiseResidualTestCount", ...
                candidateRows(finalistIndices(1)).ResidualDiagnostics.FamilywiseTestCount, ...
            "Settings", settings, ...
            "Assumptions", model_fitting.linear.LinearModelSelector.assumptions());
        end
    end

    methods (Static, Access = private)
        function assessment = assess_residual_adequacy(diagnostics)
        if ~diagnostics.Available
            status = "Unavailable";
            message = "The selected model has unavailable residual diagnostics: " + diagnostics.FailureReason;
        elseif ~diagnostics.SignificanceAvailable
            status = "NotAssessed";
            message = "Best candidate selected; residual adequacy is not established. " + diagnostics.SignificanceNote;
        elseif diagnostics.AutocorrelationSignificantCount > 0 || diagnostics.InputResidualSignificantCount > 0
            status = "StructuredResiduals";
            message = "The selected model retains significant residual correlation under the asserted inference assumptions.";
        else
            status = "NoSignificantStructureDetected";
            message = "No significant residual correlation detected under the asserted inference assumptions; this is not proof of model adequacy.";
        end
        assessment = struct('Status', status, 'Message', message);
        end

        function candidates = initialize_selection(candidates)
        defaults = struct("structureCheckAvailable", false, "structureCheckPassed", false, ...
            "structureCheckFailure", "", "feedthroughCheckAvailable", false, ...
            "hasDirectFeedthrough", false, "maximumDirectFeedthroughMagnitude", nan, ...
            "effectiveInputDelaySamples", nan, "feedthroughDescription", "not checked", ...
            "feedthroughCheckFailure", "", "screenStatus", "", "rejectionReasons", "", ...
            "selectionNote", "", "familyFinalist", false, "familyRank", nan, "selectionRank", nan, ...
            "WithinFamilyValidationPracticalEquivalent", false, ...
            "FamilyValidationPracticalEquivalenceMargin", nan, ...
            "GlobalValidationPracticalEquivalent", false, ...
            "GlobalValidationPracticalEquivalenceMargin", nan);
        for field = string(fieldnames(defaults)).'
            [candidates.(field)] = deal(defaults.(field));
        end
        end

        function validate_settings(settings, tolerance)
        validateattributes(settings.MinimumValidationFitPercent, {'numeric'}, {'scalar', 'real', 'finite'});
        validateattributes(settings.ValidationPracticalEquivalenceNrmse, {'numeric'}, ...
            {'scalar', 'real', 'finite', 'nonnegative'});
        validateattributes(settings.ResidualSignificanceLevel, {'numeric'}, ...
            {'scalar', 'real', 'finite', '>', 0, '<', 1});
        validateattributes(settings.ResidualMaximumLagSamples, {'numeric'}, ...
            {'scalar', 'finite', 'integer', 'positive'});
        validateattributes(tolerance, {'numeric'}, {'scalar', 'real', 'finite', 'nonnegative'});
        end

        function candidateRows = screen_candidates( ...
                candidateRows, settings, directFeedthroughTolerance, assessModel)
        for candidateIndex = 1:numel(candidateRows)
            candidate = candidateRows(candidateIndex);
            if isempty(candidate.model)
                candidateRows(candidateIndex).screenStatus = "REJECT";
                candidateRows(candidateIndex).rejectionReasons = "estimation failed; see candidate failure details";
                candidateRows(candidateIndex).selectionNote = "Rejected by hard screening";
                continue
            end
            rejectionReasons = strings(4, 1);
            rejectionCount = 0;
            try
                assessment = assessModel(candidate.model);
                candidateRows(candidateIndex).structureCheckAvailable = true;
                candidateRows(candidateIndex).structureCheckPassed = assessment.Passed;
                candidateRows(candidateIndex).structureCheckFailure = assessment.Message;
            catch exception
                candidateRows(candidateIndex).structureCheckAvailable = false;
                candidateRows(candidateIndex).structureCheckFailure = ...
                    string(exception.message);
            end
            try
                feedthrough = ...
                    model_fitting.ModelFitMetrics.direct_feedthrough_diagnostics( ...
                        candidate.model, directFeedthroughTolerance);
                candidateRows(candidateIndex).feedthroughCheckAvailable = true;
                candidateRows(candidateIndex).hasDirectFeedthrough = ...
                    feedthrough.HasSameSampleFeedthrough;
                candidateRows(candidateIndex).maximumDirectFeedthroughMagnitude = ...
                    feedthrough.MaximumDirectFeedthroughMagnitude;
                candidateRows(candidateIndex).effectiveInputDelaySamples = ...
                    feedthrough.EffectiveInputDelaySamples;
                candidateRows(candidateIndex).feedthroughDescription = ...
                    model_fitting.linear.LinearModelSelector.feedthrough_description(feedthrough);
            catch exception
                candidateRows(candidateIndex).feedthroughCheckAvailable = false;
                candidateRows(candidateIndex).feedthroughCheckFailure = ...
                    string(exception.message);
            end

            if ~candidateRows(candidateIndex).structureCheckAvailable
                rejectionCount = rejectionCount + 1;
                rejectionReasons(rejectionCount) = "model structure check failed: " + ...
                    candidateRows(candidateIndex).structureCheckFailure;
            elseif ~candidateRows(candidateIndex).structureCheckPassed
                rejectionCount = rejectionCount + 1;
                rejectionReasons(rejectionCount) = candidateRows(candidateIndex).structureCheckFailure;
            end
            if ~candidateRows(candidateIndex).feedthroughCheckAvailable
                rejectionCount = rejectionCount + 1;
                rejectionReasons(rejectionCount) = "direct-feedthrough check failed: " + ...
                    candidateRows(candidateIndex).feedthroughCheckFailure;
            elseif candidateRows(candidateIndex).hasDirectFeedthrough
                rejectionCount = rejectionCount + 1;
                rejectionReasons(rejectionCount) = ...
                    candidateRows(candidateIndex).feedthroughDescription;
            end
            if ~candidate.ValidationEvaluationAvailable
                rejectionCount = rejectionCount + 1;
                rejectionReasons(rejectionCount) = "validation evaluation failed: " + ...
                    candidate.ValidationEvaluationFailure;
            elseif isempty(candidate.ValidationFitPercentByExperiment) || ...
                    isempty(candidate.ValidationNrmseByExperiment) || ...
                    any(~isfinite(candidate.ValidationFitPercentByExperiment)) || ...
                    any(~isfinite(candidate.ValidationNrmseByExperiment)) || ...
                    ~isfinite(candidate.ValidationMinimumFitPercent) || ...
                    ~isfinite(candidate.ValidationMeanNrmse)
                rejectionCount = rejectionCount + 1;
                rejectionReasons(rejectionCount) = "validation simulation is nonfinite";
            elseif candidate.ValidationMinimumFitPercent < ...
                    settings.MinimumValidationFitPercent
                rejectionCount = rejectionCount + 1;
                rejectionReasons(rejectionCount) = sprintf( ...
                    "worst validation fit %.2f%% is below %.2f%% baseline", ...
                    candidate.ValidationMinimumFitPercent, ...
                    settings.MinimumValidationFitPercent);
            end

            candidateRows(candidateIndex).rejectionReasons = ...
                strjoin(rejectionReasons(1:rejectionCount), "; ");
            candidateRows(candidateIndex).screenStatus = "PASS";
            candidateRows(candidateIndex).selectionNote = "Eligible for ranking";
            if rejectionCount > 0
                candidateRows(candidateIndex).screenStatus = "REJECT";
                candidateRows(candidateIndex).selectionNote = "Rejected by hard screening";
            end
        end
        end

        function description = feedthrough_description(diagnostics)
        description = sprintf( ...
            "Dmax %.6g; same-sample D %.6g (tolerance %.3g); effective delay %.6g samples", ...
            diagnostics.MaximumDirectFeedthroughMagnitude, ...
            diagnostics.SameSampleFeedthroughMagnitude, ...
            diagnostics.Tolerance, ...
            diagnostics.EffectiveInputDelaySamples);
        end

        function candidateRows = apply_residual_significance(candidateRows, settings)
        alpha = settings.ResidualSignificanceLevel;
        % Explicit opt-in asserts the white, independent residual null and
        % stationary records. Chirp validation does not establish these assumptions.
        inferenceEnabled = false;
        if ismember("ResidualWhiteNoiseInferenceEnabled", string(fieldnames(settings)))
            validateattributes(settings.ResidualWhiteNoiseInferenceEnabled, ...
                {'logical'}, {'scalar'});
            inferenceEnabled = settings.ResidualWhiteNoiseInferenceEnabled;
        end
        totalTestCount = 0;
        for candidateIndex = 1:numel(candidateRows)
            diagnostics = candidateRows(candidateIndex).ResidualDiagnostics;
            if diagnostics.Available
                totalTestCount = totalTestCount + ...
                    numel(diagnostics.AutocorrelationValues) + ...
                    numel(diagnostics.InputResidualCrossCorrelationValues);
            end
        end
        totalTestCount = max(totalTestCount, 1);
        perTestAlpha = alpha / totalTestCount;

        for candidateIndex = 1:numel(candidateRows)
            diagnostics = candidateRows(candidateIndex).ResidualDiagnostics;
            diagnostics.FamilywiseTestCount = totalTestCount;
            diagnostics.SignificanceLevel = alpha;
            diagnostics.SignificanceAvailable = diagnostics.Available && inferenceEnabled;
            diagnostics.SignificanceNote = ...
                "Not assessed: white, independent residual null and stationarity not asserted.";
            if diagnostics.SignificanceAvailable
                diagnostics.SignificanceNote = ...
                    "Approximate Bonferroni normal bounds under explicitly asserted white, independent residual null.";
                autoCriticalLimits = sqrt(2) * erfcinv(perTestAlpha) ./ ...
                    sqrt(diagnostics.AutocorrelationSampleCounts);
                crossCriticalLimits = sqrt(2) * erfcinv(perTestAlpha) ./ ...
                    sqrt(diagnostics.InputResidualSampleCounts);
                autoSignificant = ...
                    abs(diagnostics.AutocorrelationValues) > autoCriticalLimits;
                crossSignificant = ...
                    abs(diagnostics.InputResidualCrossCorrelationValues) > ...
                    crossCriticalLimits;
                diagnostics.AutocorrelationSignificantCount = sum(autoSignificant);
                diagnostics.InputResidualSignificantCount = sum(crossSignificant);
                significantValues = [ ...
                    abs(diagnostics.AutocorrelationValues(autoSignificant)); ...
                    abs(diagnostics.InputResidualCrossCorrelationValues(crossSignificant))];
                diagnostics.ResidualStructureEnergy = sum(significantValues .^ 2);
                diagnostics.MaximumSignificantResidualCorrelation = 0;
                if ~isempty(significantValues)
                    diagnostics.MaximumSignificantResidualCorrelation = ...
                        max(significantValues);
                end
                diagnostics.AutocorrelationCriticalLimits = autoCriticalLimits;
                diagnostics.InputResidualCriticalLimits = crossCriticalLimits;
                criticalLimits = [autoCriticalLimits(:); crossCriticalLimits(:)];
                if ~isempty(criticalLimits)
                    diagnostics.FamilywiseCriticalLimit = max(criticalLimits);
                end
            else
                diagnostics.AutocorrelationSignificantCount = nan;
                diagnostics.InputResidualSignificantCount = nan;
                diagnostics.FamilywiseCriticalLimit = nan;
                diagnostics.AutocorrelationCriticalLimits = zeros(0, 1);
                diagnostics.InputResidualCriticalLimits = zeros(0, 1);
                diagnostics.ResidualStructureEnergy = nan;
                diagnostics.MaximumSignificantResidualCorrelation = nan;
            end
            if ~diagnostics.Available
                diagnostics.AutocorrelationSignificantCount = nan;
                diagnostics.InputResidualSignificantCount = nan;
                diagnostics.MaximumAutocorrelation = Inf;
                diagnostics.MaximumInputResidualCrossCorrelation = Inf;
                diagnostics.ResidualStructureEnergy = Inf;
                diagnostics.MaximumSignificantResidualCorrelation = Inf;
            end
            candidateRows(candidateIndex).ResidualDiagnostics = diagnostics;
        end
        end

        function candidates = select_family_finalists(candidates, eligibleIndices, settings)
        for family = unique([candidates(eligibleIndices).family], "stable")
            indices = eligibleIndices([candidates(eligibleIndices).family] == family);
            [candidates, equivalent] = ...
                model_fitting.linear.LinearModelSelector.mark_validation_practical_equivalence( ...
                    candidates, indices, settings.ValidationPracticalEquivalenceNrmse, false);
            ranked = model_fitting.linear.LinearModelSelector.rank_candidates( ...
                candidates, indices, equivalent, true);
            for rank = 1:numel(ranked)
                candidates(ranked(rank)).familyRank = rank;
                candidates(ranked(rank)).selectionNote = "Ranked within family";
            end
            candidates(ranked(1)).familyFinalist = true;
            candidates(ranked(1)).selectionNote = "Family finalist";
        end
        end

        function ranked = rank_candidates(candidates, indices, equivalent, withinFamily)
        rows = candidates(indices);
        residuals = [rows.ResidualDiagnostics];
        loss = [rows.ValidationMeanNrmse].';
        performanceTier = loss;
        performanceTier(equivalent) = 0;
        distance = [rows.MinimumPoleZeroRelativeDistance].';
        fragility = zeros(size(distance));
        fragility(isfinite(distance) & distance > 0) = ...
            1 ./ distance(isfinite(distance) & distance > 0);
        fragility(distance == 0 | isinf(distance)) = Inf;
        key = [~equivalent(:), performanceTier, ~[residuals.Available].', ...
            [rows.StateOrder].', [rows.FreeParameterCount].', loss, ...
            [rows.MinrealRemovedStateCount].', fragility, ...
            [residuals.MaximumAutocorrelation].', ...
            [residuals.MaximumInputResidualCrossCorrelation].', ...
            [residuals.MaximumNormalizedResidualBias].'];
        % BIC is a final within-family tie-breaker only.
        if withinFamily && all(isfinite([rows(equivalent).BIC]))
            key(:, end + 1) = [rows.BIC].';
        end
        [~, order] = sortrows(key);
        ranked = indices(order);
        end

        function candidates = rank_family_finalists(candidates, finalistIndices, settings)
        eligible = find([candidates.screenStatus] == "PASS");
        [candidates, ~] = ...
            model_fitting.linear.LinearModelSelector.mark_validation_practical_equivalence( ...
                candidates, eligible, settings.ValidationPracticalEquivalenceNrmse, true);
        equivalent = [candidates(finalistIndices).GlobalValidationPracticalEquivalent].';
        ranked = model_fitting.linear.LinearModelSelector.rank_candidates( ...
            candidates, finalistIndices, equivalent, false);
        for rank = 1:numel(ranked)
            candidates(ranked(rank)).selectionRank = rank;
            candidates(ranked(rank)).selectionNote = ...
                "Family finalist; validation band, diagnostic availability, simplicity, then actual validation loss";
        end
        candidates(ranked(1)).selectionNote = ...
            "Selected within validation band; lower loss preferred at equal order and parameter count";
        end

        function values = assumptions()
        values = [ ...
            "Validation is zero-state MATLAB compare simulation; per-run and worst-run fits are retained."; ...
            "Practical equivalence applies to every paired run; repeated-run SE does not define practical importance."; ...
            "Within equivalence, prefer usable diagnostics and lower complexity; equal complexity prefers lower validation loss."; ...
            "Residuals are one-step errors, normalized with zero-lag ACF excluded. Optional Bonferroni normal bounds require a white, independent residual null and stationarity; they are approximate."; ...
            "BIC breaks ties within families only; likelihood assumptions still apply."; ...
            "Extrapolation and out-of-band frequency behavior are reported without affecting ranking."; ...
            "Use simulation-error diagnostics for optional initial-state, simulation-error, and repeatability investigation."];
        end

        function [candidates, equivalent] = mark_validation_practical_equivalence( ...
                candidates, indices, margin, globalComparison)
        equivalent = model_fitting.ModelFitMetrics.practical_equivalence( ...
            {candidates(indices).ValidationNrmseByExperiment}, margin);
        for position = 1:numel(indices)
            index = indices(position);
            if globalComparison
                candidates(index).GlobalValidationPracticalEquivalent = equivalent(position);
                candidates(index).GlobalValidationPracticalEquivalenceMargin = margin;
            else
                candidates(index).WithinFamilyValidationPracticalEquivalent = equivalent(position);
                candidates(index).FamilyValidationPracticalEquivalenceMargin = margin;
            end
        end
        end
    end
end
