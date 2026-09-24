classdef LinearControllerRobustnessChecker
    methods
        function result = run(obj, controller, requirements, modelUncertainty)
        plant = controller.Plant;
        pidController = controller.PidController;
        loop = controller.Loop;

        fprintf("Controller robustness: checking plant structure...\n");
        plantStabilityCheck = obj.check_plant_stability(plant);
        plantDelayCheck = obj.check_plant_delay(plant, requirements);
        fprintf("  plant stable=%s, direct feedthrough=%s\n", ...
            string(plantStabilityCheck.Passed), ...
            string(~plantDelayCheck.Passed));

        fprintf("Controller robustness: checking nominal margins...\n");
        nominalMetrics = obj.local_loop_metrics(loop);
        nominalMarginCheck = obj.check_nominal_margins(nominalMetrics, requirements);
        fprintf("  closed-loop stable=%s, GM=%s, PM=%s, Ms=%s\n", ...
            string(nominalMetrics.closedLoopStable), ...
            obj.format_db(nominalMetrics.gainMarginDb), ...
            obj.format_degrees(nominalMetrics.phaseMarginDeg), ...
            obj.format_unitless(nominalMetrics.sensitivityPeak));

        fprintf("Controller robustness: checking %.0f identified model families...\n", ...
            numel(modelUncertainty.FamilyBestCandidates));
        modelFamilyResult = obj.evaluate_model_families( ...
            pidController, ...
            requirements, ...
            modelUncertainty);
        modelFamilyCheck = obj.check_model_families(modelFamilyResult);

        fprintf("Controller robustness: checking frequency-dependent plant uncertainty...\n");
        uncertaintyResult = obj.evaluate_multiplicative_uncertainty( ...
            loop, ...
            modelUncertainty);
        uncertaintyCheck = obj.check_multiplicative_uncertainty(uncertaintyResult);
        fprintf("  worst W*|T|=%.3f at %.3f rad/s\n", ...
            uncertaintyResult.worstCaseIndex, ...
            uncertaintyResult.worstCaseFrequencyRadPerSecond);

        fprintf("Controller robustness: checking disk margins...\n");
        diskMetrics = obj.local_disk_margin_metrics(loop, requirements);
        diskMarginCheck = obj.check_disk_margins(diskMetrics, requirements);
        fprintf("  disk gain=[%s, %s], phase=+/-%s\n", ...
            obj.format_db(diskMetrics.gainLowerDb), ...
            obj.format_db(diskMetrics.gainUpperDb), ...
            obj.format_degrees(diskMetrics.phaseMarginDeg));

        result = obj.build_result( ...
            plantStabilityCheck, ...
            plantDelayCheck, ...
            requirements, ...
            modelUncertainty, ...
            nominalMetrics, ...
            nominalMarginCheck, ...
            modelFamilyResult, ...
            modelFamilyCheck, ...
            uncertaintyResult, ...
            uncertaintyCheck, ...
            diskMetrics, ...
            diskMarginCheck);

        obj.print_controller_robustness_summary(result);
        end
    end

    methods (Access = private)
        function result = build_result(obj, ...
                plantStabilityCheck, plantDelayCheck, requirements, ...
                modelUncertainty, nominalMetrics, nominalMarginCheck, ...
                modelFamilyResult, modelFamilyCheck, uncertaintyResult, ...
                uncertaintyCheck, diskMetrics, diskMarginCheck)
        controllerIsRobust = obj.has_robust_controller( ...
            plantStabilityCheck, ...
            plantDelayCheck, ...
            nominalMarginCheck, ...
            uncertaintyCheck, ...
            diskMarginCheck);

        result = struct( ...
            "PlantIsStable", plantStabilityCheck.Passed, ...
            "PlantHasDirectFeedthrough", ~plantDelayCheck.Passed, ...
            "PlantStabilityCheck", plantStabilityCheck, ...
            "PlantDelayCheck", plantDelayCheck, ...
            "Requirements", requirements, ...
            "ModelUncertainty", modelUncertainty, ...
            "NominalMetrics", nominalMetrics, ...
            "NominalIsRobust", nominalMarginCheck.Passed, ...
            "NominalMarginCheck", nominalMarginCheck, ...
            "ModelFamilyResult", modelFamilyResult, ...
            "ModelFamilyCheck", modelFamilyCheck, ...
            "UncertaintyResult", uncertaintyResult, ...
            "UncertaintyCheck", uncertaintyCheck, ...
            "DiskMetrics", diskMetrics, ...
            "DiskMarginCheck", diskMarginCheck, ...
            "ControllerIsRobust", controllerIsRobust);
        end

        function robust = has_robust_controller(~, ...
                plantStabilityCheck, plantDelayCheck, nominalMarginCheck, ...
                uncertaintyCheck, diskMarginCheck)
        robust = ...
            plantStabilityCheck.Passed && ...
            plantDelayCheck.Passed && ...
            nominalMarginCheck.Passed && ...
            uncertaintyCheck.Passed && ...
            diskMarginCheck.Passed;
        end

        function check = check_plant_stability(obj, plant)
        plantIsStable = obj.is_stable_for_analysis(plant);
        check = struct( ...
            "Name", "identified plant is stable", ...
            "Passed", plantIsStable, ...
            "Context", "plant stability must hold before controller synthesis is trusted");
        end

        function check = check_plant_delay(obj, plant, requirements)
        plantHasDirectFeedthrough = obj.has_direct_feedthrough(plant, requirements);
        if plantHasDirectFeedthrough
            context = "direct feedthrough detected; rerun model fitting with strictly causal candidates before generating hardware controller code";
        else
            context = "no direct feedthrough detected in selected plant model";
        end

        check = struct( ...
            "Name", "identified plant is strictly causal", ...
            "Passed", ~plantHasDirectFeedthrough, ...
            "Context", context);
        end

        function check = check_nominal_margins(obj, metrics, requirements)
        nominalIsRobust = obj.loop_metrics_pass(metrics, requirements);
        check = struct( ...
            "Name", "nominal loop margins", ...
            "Passed", nominalIsRobust, ...
            "Context", sprintf( ...
                "closed-loop stable=%s; GM %s (need >= %s), PM %s (need >= %s), Ms %s (need <= %.2f)", ...
                string(metrics.closedLoopStable), ...
                obj.format_db(metrics.gainMarginDb), ...
                obj.format_db(requirements.minimumGainMarginDb), ...
                obj.format_degrees(metrics.phaseMarginDeg), ...
                obj.format_degrees(requirements.minimumPhaseMarginDeg), ...
                obj.format_unitless(metrics.sensitivityPeak), ...
                requirements.maximumSensitivityPeak));
        end

        function check = check_model_families(obj, modelFamilyResult)
        check = struct( ...
            "Name", "model-family diagnostic", ...
            "Passed", modelFamilyResult.failureCount == 0, ...
            "Context", sprintf( ...
                "%.0f/%.0f identified families failed; worst GM %s, worst PM %s, worst Ms %s", ...
                modelFamilyResult.failureCount, ...
                modelFamilyResult.familyCount, ...
                obj.format_db(modelFamilyResult.worstGainMarginDb), ...
                obj.format_degrees(modelFamilyResult.worstPhaseMarginDeg), ...
                obj.format_unitless(modelFamilyResult.worstSensitivityPeak)));
        end

        function check = check_multiplicative_uncertainty(~, uncertaintyResult)
        check = struct( ...
            "Name", "frequency-dependent plant uncertainty", ...
            "Passed", uncertaintyResult.isRobustlyStable, ...
            "Context", sprintf( ...
                "worst W*|T| %.3f at %.3f rad/s; robust stability requires less than 1", ...
                uncertaintyResult.worstCaseIndex, ...
                uncertaintyResult.worstCaseFrequencyRadPerSecond));
        end

        function check = check_disk_margins(obj, diskMetrics, requirements)
        check = struct( ...
            "Name", "deterministic disk margin", ...
            "Passed", diskMetrics.isRobust, ...
            "Context", sprintf( ...
                "simultaneous gain [%s, %s] and phase +/-%s; need at least [-%s, +%s] and +/-%s", ...
                obj.format_db(diskMetrics.gainLowerDb), ...
                obj.format_db(diskMetrics.gainUpperDb), ...
                obj.format_degrees(diskMetrics.phaseMarginDeg), ...
                obj.format_db(requirements.diskGainMarginDb), ...
                obj.format_db(requirements.diskGainMarginDb), ...
                obj.format_degrees(requirements.diskPhaseMarginDeg)));
        end

        function print_controller_robustness_summary(obj, result)
        checks = [
            result.PlantStabilityCheck
            result.PlantDelayCheck
            result.NominalMarginCheck
            result.UncertaintyCheck
            result.DiskMarginCheck
            ];

        fprintf('\n===================================================\n');
        fprintf('    LINEAR CONTROLLER ROBUSTNESS SUMMARY            \n');
        fprintf('===================================================\n');
        fprintf('Status                    : %s\n', ...
            reporting.StatusText.format(obj.overall_status(result)));
        fprintf('Results:\n');

        for checkIndex = 1:numel(checks)
            obj.print_check_result(checks(checkIndex));
        end

        fprintf('===================================================\n\n');
        end

        function status = overall_status(~, result)
        if result.ControllerIsRobust
            status = "PASS";
        else
            status = "FAIL";
        end
        end

        function print_check_result(obj, check)
        fprintf("  [%s] %s -- %s\n", ...
            obj.check_status(check), ...
            char(check.Name), ...
            char(check.Context));
        end

        function status = check_status(~, check)
        if check.Passed
            status = reporting.StatusText.pass_fail(true);
        else
            status = reporting.StatusText.pass_fail(false);
        end
        end

        function metrics = local_loop_metrics(obj, loop)
        loopStateSpace = ss(loop);
        unityFeedback = obj.make_unity_feedback_model(loopStateSpace);
        closedLoop = feedback(loopStateSpace, unityFeedback);
        sensitivity = feedback(unityFeedback, loopStateSpace);
        [gainMargin, phaseMargin] = margin(loopStateSpace);

        metrics = struct();
        metrics.closedLoopStable = obj.is_stable_for_analysis(closedLoop);
        metrics.gainMarginDb = obj.gain_margin_to_db(gainMargin);
        metrics.phaseMarginDeg = obj.phase_margin_value(phaseMargin);
        metrics.sensitivityPeak = obj.infinity_norm(sensitivity);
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

        result = struct();
        result.familyCount = familyCount;
        result.failureCount = 0;
        result.worstGainMarginDb = Inf;
        result.worstPhaseMarginDeg = Inf;
        result.worstSensitivityPeak = 0;

        for familyIndex = 1:familyCount
            candidate = candidates(familyIndex);
            familyNames(familyIndex) = candidate.name;
            candidatePlant = obj.match_sample_time( ...
                candidate.model, ...
                pidController.Ts);
            familyLoop = series(pidController, candidatePlant);
            metrics = obj.local_loop_metrics(familyLoop);
            familyMetrics(familyIndex) = metrics;

            result.worstGainMarginDb = min( ...
                result.worstGainMarginDb, ...
                metrics.gainMarginDb);
            result.worstPhaseMarginDeg = min( ...
                result.worstPhaseMarginDeg, ...
                metrics.phaseMarginDeg);
            result.worstSensitivityPeak = max( ...
                result.worstSensitivityPeak, ...
                metrics.sensitivityPeak);

            passed = obj.loop_metrics_pass(metrics, requirements);
            familyPassed(familyIndex) = passed;
            if ~passed
                result.failureCount = result.failureCount + 1;
            end

            fprintf("  %s: stable=%s, GM=%s, PM=%s, Ms=%s [%s]\n", ...
                candidate.name, ...
                string(metrics.closedLoopStable), ...
                obj.format_db(metrics.gainMarginDb), ...
                obj.format_degrees(metrics.phaseMarginDeg), ...
                obj.format_unitless(metrics.sensitivityPeak), ...
                reporting.StatusText.pass_fail(passed));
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
            "sensitivityPeak", Inf);
        end

        function metrics = local_disk_margin_metrics(obj, loop, requirements)
        loopStateSpace = ss(loop);
        diskMargin = diskmargin(loopStateSpace);
        gainMargins = diskMargin.GainMargin(:);
        phaseMargins = abs(diskMargin.PhaseMargin(:));

        metrics = struct();
        metrics.gainLowerDb = -Inf;
        metrics.gainUpperDb = -Inf;
        metrics.phaseMarginDeg = -Inf;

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

        function stable = is_stable_for_analysis(~, model)
        stabilityModel = model;
        if hasdelay(stabilityModel) && stabilityModel.Ts > 0
            stabilityModel = absorbDelay(stabilityModel);
        end

        stable = isstable(stabilityModel);
        end

        function hasDirectFeedthrough = has_direct_feedthrough(~, plant, requirements)
        [~, ~, ~, directMatrix] = ssdata(ss(plant));
        hasDirectFeedthrough = any(abs(directMatrix(:)) > requirements.directFeedthroughTolerance);
        end

        function unityFeedback = make_unity_feedback_model(~, loopStateSpace)
        if loopStateSpace.Ts == 0
            unityFeedback = ss([], [], [], 1);
            return
        end

        unityFeedback = ss([], [], [], 1, loopStateSpace.Ts);
        end

        function value = gain_margin_to_db(~, gainMargin)
        if isempty(gainMargin) || ~isscalar(gainMargin) || gainMargin <= 0 || isnan(gainMargin)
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

        function text = format_db(~, value)
        if isinf(value)
            if value > 0
                text = "Inf dB";
            else
                text = "-Inf dB";
            end
            return
        end

        if isnan(value)
            text = "NaN dB";
            return
        end

        text = sprintf("%.1f dB", value);
        end

        function text = format_degrees(~, value)
        if isinf(value)
            if value > 0
                text = "Inf deg";
            else
                text = "-Inf deg";
            end
            return
        end

        if isnan(value)
            text = "NaN deg";
            return
        end

        text = sprintf("%.1f deg", value);
        end

        function text = format_unitless(~, value)
        if isinf(value)
            text = "Inf";
            return
        end

        if isnan(value)
            text = "NaN";
            return
        end

        text = sprintf("%.2f", value);
        end
    end
end
