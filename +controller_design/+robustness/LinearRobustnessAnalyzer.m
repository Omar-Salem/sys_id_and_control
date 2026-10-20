classdef LinearRobustnessAnalyzer
    methods
        function metrics = loop_metrics(obj, loop)
        loopStateSpace = ss(loop);
        unityFeedback = obj.make_unity_feedback_model(loopStateSpace);
        closedLoop = feedback(loopStateSpace, unityFeedback);
        sensitivity = feedback(unityFeedback, loopStateSpace);
        [gainMargin, phaseMargin] = margin(loopStateSpace);
        allMargins = allmargin(loopStateSpace);
        allGainMarginsDb = arrayfun( ...
            @(value) obj.gain_margin_to_db(value), allMargins.GainMargin(:));

        metrics = struct( ...
            "closedLoopStable", obj.is_stable(closedLoop), ...
            "gainMarginDb", obj.gain_margin_to_db(gainMargin), ...
            "phaseMarginDeg", obj.phase_margin_value(phaseMargin), ...
            "sensitivityPeak", obj.infinity_norm(sensitivity), ...
            "allGainMarginsDb", allGainMarginsDb, ...
            "gainMarginFrequenciesRadPerSecond", allMargins.GMFrequency(:), ...
            "allPhaseMarginsDeg", allMargins.PhaseMargin(:), ...
            "phaseMarginFrequenciesRadPerSecond", allMargins.PMFrequency(:));
        end

        function passes = loop_metrics_pass(~, metrics, requirements)
        passes = ...
            metrics.closedLoopStable && ...
            metrics.gainMarginDb >= requirements.minimumGainMarginDb && ...
            metrics.phaseMarginDeg >= requirements.minimumPhaseMarginDeg && ...
            metrics.sensitivityPeak <= requirements.maximumSensitivityPeak;
        end

        function result = evaluate_model_families(obj, ...
                pidController, requirements, modelUncertainty)
        candidates = modelUncertainty.FamilyBestCandidates;
        familyCount = numel(candidates);
        familyNames = strings(familyCount, 1);
        familyMetrics = repmat(obj.empty_loop_metrics(), familyCount, 1);
        familyPassed = false(familyCount, 1);

        result = struct( ...
            "familyCount", familyCount, ...
            "failureCount", 0, ...
            "worstGainMarginDb", Inf, ...
            "worstPhaseMarginDeg", Inf, ...
            "worstSensitivityPeak", 0);

        for familyIndex = 1:familyCount
            candidate = candidates(familyIndex);
            familyNames(familyIndex) = candidate.name;
            candidatePlant = obj.match_sample_time( ...
                candidate.model, pidController.Ts);
            familyLoop = series(pidController, candidatePlant);
            metrics = obj.loop_metrics(familyLoop);
            familyMetrics(familyIndex) = metrics;

            result.worstGainMarginDb = min( ...
                result.worstGainMarginDb, metrics.gainMarginDb);
            result.worstPhaseMarginDeg = min( ...
                result.worstPhaseMarginDeg, metrics.phaseMarginDeg);
            result.worstSensitivityPeak = max( ...
                result.worstSensitivityPeak, metrics.sensitivityPeak);

            passed = obj.loop_metrics_pass(metrics, requirements);
            familyPassed(familyIndex) = passed;
            if ~passed
                result.failureCount = result.failureCount + 1;
            end
        end

        result.familyNames = familyNames;
        result.familyMetrics = familyMetrics;
        result.familyPassed = familyPassed;
        end

        function result = evaluate_multiplicative_uncertainty(~, ...
                loop, modelUncertainty)
        frequencyRadPerSecond = modelUncertainty.FrequencyRadPerSecond;
        loopResponse = squeeze(freqresp(tf(loop), frequencyRadPerSecond));
        loopResponse = loopResponse(:);
        complementarySensitivity = loopResponse ./ (1 + loopResponse);
        robustStabilityIndex = ...
            modelUncertainty.RelativeErrorEnvelope(:) .* ...
            abs(complementarySensitivity);
        [worstCaseIndex, worstFrequencyIndex] = max(robustStabilityIndex);

        result = struct( ...
            "robustStabilityIndex", robustStabilityIndex, ...
            "worstCaseIndex", worstCaseIndex, ...
            "worstCaseFrequencyRadPerSecond", ...
                frequencyRadPerSecond(worstFrequencyIndex), ...
            "isRobustlyStable", worstCaseIndex < 1);
        end

        function metrics = disk_margin_metrics(obj, loop, requirements)
        diskMargin = diskmargin(ss(loop));
        gainMargins = diskMargin.GainMargin(:);
        phaseMargins = abs(diskMargin.PhaseMargin(:));

        metrics = struct( ...
            "gainLowerDb", -Inf, ...
            "gainUpperDb", -Inf, ...
            "phaseMarginDeg", -Inf);
        if numel(gainMargins) >= 2
            metrics.gainLowerDb = obj.gain_margin_to_db(gainMargins(1));
            metrics.gainUpperDb = obj.gain_margin_to_db(gainMargins(2));
        end

        validPhaseMargins = phaseMargins(~isnan(phaseMargins));
        if ~isempty(validPhaseMargins)
            metrics.phaseMarginDeg = min(validPhaseMargins);
        end

        metrics.isRobust = ...
            metrics.gainLowerDb <= -requirements.diskGainMarginDb && ...
            metrics.gainUpperDb >= requirements.diskGainMarginDb && ...
            metrics.phaseMarginDeg >= requirements.diskPhaseMarginDeg;
        end

        function stable = is_stable(~, model)
        stabilityModel = model;
        if hasdelay(stabilityModel) && stabilityModel.Ts > 0
            stabilityModel = absorbDelay(stabilityModel);
        end
        stable = isstable(stabilityModel);
        end

        function [hasDirectFeedthrough, diagnostics] = has_direct_feedthrough(~, plant, requirements)
        stateSpace = ss(plant);
        [~, ~, ~, rawDirectMatrix] = ssdata(stateSpace);
        % The realization D excludes transport delays. For discrete plants,
        % absorb delays exactly as states before testing same-sample response.
        % This preserves the tolerance and the actual input/output behavior.
        if stateSpace.Ts > 0
            stateSpace = absorbDelay(stateSpace);
        end
        [~, ~, ~, directMatrix] = ssdata(stateSpace);
        hasDirectFeedthrough = any( ...
            abs(directMatrix(:)) > requirements.directFeedthroughTolerance);
        diagnostics = struct( ...
            "RawDirectFeedthroughMagnitude", max(abs(rawDirectMatrix(:))), ...
            "EffectiveDirectFeedthroughMagnitude", max(abs(directMatrix(:))), ...
            "SampleTimeSeconds", stateSpace.Ts, ...
            "Tolerance", requirements.directFeedthroughTolerance);
        end
    end

    methods (Access = private)
        function matchedModel = match_sample_time(~, model, targetSampleTime)
        matchedModel = tf(model);
        modelSampleTime = matchedModel.Ts;
        if targetSampleTime < 0 || modelSampleTime < 0
            error("ControllerRobustness:InvalidSampleTime", ...
                "Controller and candidate models must have fixed sample times.");
        end

        if targetSampleTime == 0
            if modelSampleTime > 0
                matchedModel = d2c(matchedModel, "tustin");
            end
            return
        end
        if modelSampleTime == 0
            matchedModel = c2d(matchedModel, targetSampleTime, "tustin");
            return
        end

        tolerance = max(eps(targetSampleTime), 1e-12);
        if abs(modelSampleTime - targetSampleTime) > tolerance
            matchedModel = d2d(matchedModel, targetSampleTime, "tustin");
        end
        end

        function metrics = empty_loop_metrics(~)
        metrics = struct( ...
            "closedLoopStable", false, ...
            "gainMarginDb", -Inf, ...
            "phaseMarginDeg", -Inf, ...
            "sensitivityPeak", Inf, ...
            "allGainMarginsDb", zeros(0, 1), ...
            "gainMarginFrequenciesRadPerSecond", zeros(0, 1), ...
            "allPhaseMarginsDeg", zeros(0, 1), ...
            "phaseMarginFrequenciesRadPerSecond", zeros(0, 1));
        end

        function unityFeedback = make_unity_feedback_model(~, loopStateSpace)
        if loopStateSpace.Ts == 0
            unityFeedback = ss([], [], [], 1);
            return
        end
        unityFeedback = ss([], [], [], 1, loopStateSpace.Ts);
        end

        function value = gain_margin_to_db(~, gainMargin)
        if isempty(gainMargin) || ~isscalar(gainMargin) || ...
                gainMargin <= 0 || isnan(gainMargin)
            value = -Inf;
            return
        end
        if isinf(gainMargin)
            value = Inf;
            return
        end
        value = 20 * log10(gainMargin);
        end

        function value = phase_margin_value(~, phaseMargin)
        if isempty(phaseMargin) || ~isscalar(phaseMargin) || isnan(phaseMargin)
            value = -Inf;
            return
        end
        value = phaseMargin;
        end

        function value = infinity_norm(~, model)
        try
            value = norm(model, inf);
        catch
            value = Inf;
        end
        end
    end
end
