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

        fprintf("Controller robustness: Monte Carlo gain uncertainty %.0f trials (+/-%.0f%%)\n", ...
            requirements.monteCarloTrialCount, ...
            100 * modelUncertainty.PlantGainTolerance);
        monteCarloResult = obj.evaluate_gain_uncertainty_trials( ...
            plant, ...
            pidController, ...
            requirements, ...
            modelUncertainty);
        gainUncertaintyCheck = obj.check_gain_uncertainty(monteCarloResult);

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
            monteCarloResult, ...
            gainUncertaintyCheck, ...
            diskMetrics, ...
            diskMarginCheck);

        obj.print_controller_robustness_summary(result);
        end
    end

    methods (Access = private)
        function result = build_result(obj, ...
                plantStabilityCheck, plantDelayCheck, requirements, ...
                modelUncertainty, nominalMetrics, nominalMarginCheck, ...
                monteCarloResult, gainUncertaintyCheck, diskMetrics, diskMarginCheck)
        controllerIsDeployable = obj.has_deployable_controller( ...
            plantStabilityCheck, ...
            plantDelayCheck, ...
            nominalMarginCheck, ...
            gainUncertaintyCheck, ...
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
            "MonteCarloResult", monteCarloResult, ...
            "GainUncertaintyCheck", gainUncertaintyCheck, ...
            "DiskMetrics", diskMetrics, ...
            "DiskMarginCheck", diskMarginCheck, ...
            "ControllerIsDeployable", controllerIsDeployable);
        end

        function deployable = has_deployable_controller(~, ...
                plantStabilityCheck, plantDelayCheck, nominalMarginCheck, ...
                gainUncertaintyCheck, diskMarginCheck)
        deployable = ...
            plantStabilityCheck.Passed && ...
            plantDelayCheck.Passed && ...
            nominalMarginCheck.Passed && ...
            gainUncertaintyCheck.Passed && ...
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

        function check = check_gain_uncertainty(obj, monteCarloResult)
        check = struct( ...
            "Name", "gain-uncertainty Monte Carlo", ...
            "Passed", monteCarloResult.failureCount == 0, ...
            "Context", sprintf( ...
                "%.0f/%.0f trials violated +/-%.0f%% plant-gain uncertainty; worst GM %s, worst PM %s, worst Ms %s", ...
                monteCarloResult.failureCount, ...
                monteCarloResult.trialCount, ...
                100 * monteCarloResult.tolerance, ...
                obj.format_db(monteCarloResult.worstGainMarginDb), ...
                obj.format_degrees(monteCarloResult.worstPhaseMarginDeg), ...
                obj.format_unitless(monteCarloResult.worstSensitivityPeak)));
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
            result.GainUncertaintyCheck
            result.DiskMarginCheck
            ];

        fprintf('\n===================================================\n');
        fprintf('    LINEAR CONTROLLER ROBUSTNESS SUMMARY            \n');
        fprintf('===================================================\n');
        fprintf('Status                    : %s\n', ...
            core.StatusText.format(obj.overall_status(result)));
        fprintf('Results:\n');

        for checkIndex = 1:numel(checks)
            obj.print_check_result(checks(checkIndex));
        end

        fprintf('===================================================\n\n');
        end

        function status = overall_status(~, result)
        if result.ControllerIsDeployable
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
            status = core.StatusText.pass_fail(true);
        else
            status = core.StatusText.pass_fail(false);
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

        function result = evaluate_gain_uncertainty_trials(obj, ...
                plant, pidController, requirements, modelUncertainty)
        previousRandomState = rng;
        randomStateCleanup = onCleanup(@() rng(previousRandomState));
        rng(1, "twister");
        progressPrintInterval = floor(requirements.monteCarloTrialCount / 5);

        result = struct();
        result.trialCount = requirements.monteCarloTrialCount;
        result.tolerance = modelUncertainty.PlantGainTolerance;
        result.failureCount = 0;
        result.worstGainMarginDb = Inf;
        result.worstPhaseMarginDeg = Inf;
        result.worstSensitivityPeak = 0;

        for trialIndex = 1:requirements.monteCarloTrialCount
            randomFactor = 1 + ...
                (2 * rand() - 1) * modelUncertainty.PlantGainTolerance;
            randomPlant = plant * randomFactor;
            randomLoop = series(pidController, randomPlant);
            randomMetrics = obj.local_loop_metrics(randomLoop);

            result.worstGainMarginDb = min( ...
                result.worstGainMarginDb, ...
                randomMetrics.gainMarginDb);
            result.worstPhaseMarginDeg = min( ...
                result.worstPhaseMarginDeg, ...
                randomMetrics.phaseMarginDeg);
            result.worstSensitivityPeak = max( ...
                result.worstSensitivityPeak, ...
                randomMetrics.sensitivityPeak);

            if ~obj.loop_metrics_pass(randomMetrics, requirements)
                result.failureCount = result.failureCount + 1;
            end

            if trialIndex == 1 || ...
                    mod(trialIndex, progressPrintInterval) == 0 || ...
                    trialIndex == requirements.monteCarloTrialCount
                fprintf("  Monte Carlo %.0f/%.0f, failures %.0f\n", ...
                    trialIndex, ...
                    requirements.monteCarloTrialCount, ...
                    result.failureCount);
            end
        end

        clear randomStateCleanup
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
