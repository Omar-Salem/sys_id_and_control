classdef LinearControllerDesigner
    methods
        function result = run(obj, cfg, modelFit)
        fprintf("Controller robustness: loading configuration...\n");
        closedLoopMcuProjectPath = cfg.closedLoopMCUProject.path;
        limits = obj.make_robustness_limits();

        fprintf("Controller robustness: checking plant structure...\n");
        plant = tf(modelFit.BestModel);
        plantIsStable = isstable(plant);
        plantHasDirectFeedthrough = obj.has_direct_feedthrough(plant);
        fprintf("  plant stable=%s, direct feedthrough=%s\n", ...
            string(plantIsStable), ...
            string(plantHasDirectFeedthrough));

        fprintf("Controller robustness: tuning PIDF controller...\n");
        pidController = pidtune(plant, "PIDF");
        loop = series(pidController, plant);

        fprintf("Controller robustness: checking nominal margins...\n");
        nominalMetrics = obj.local_loop_metrics(loop);
        nominalIsRobust = obj.loop_metrics_pass(nominalMetrics, limits);
        fprintf("  closed-loop stable=%s, GM=%s, PM=%s, Ms=%s\n", ...
            string(nominalMetrics.closedLoopStable), ...
            obj.format_db(nominalMetrics.gainMarginDb), ...
            obj.format_degrees(nominalMetrics.phaseMarginDeg), ...
            obj.format_unitless(nominalMetrics.sensitivityPeak));

        monteCarloTrialCount = 500;
        plantGainTolerance = 0.15;
        fprintf("Controller robustness: Monte Carlo gain uncertainty %.0f trials (+/-%.0f%%)\n", ...
            monteCarloTrialCount, ...
            100 * plantGainTolerance);
        monteCarloResult = obj.evaluate_gain_uncertainty_trials( ...
            plant, ...
            pidController, ...
            limits, ...
            monteCarloTrialCount, ...
            plantGainTolerance);

        fprintf("Controller robustness: checking disk margins...\n");
        diskMetrics = obj.local_disk_margin_metrics(loop, limits);
        fprintf("  disk gain=[%s, %s], phase=+/-%s\n", ...
            obj.format_db(diskMetrics.gainLowerDb), ...
            obj.format_db(diskMetrics.gainUpperDb), ...
            obj.format_degrees(diskMetrics.phaseMarginDeg));

        plantIsUsable = plantIsStable && ~plantHasDirectFeedthrough;
        controllerIsDeployable = ...
            plantIsUsable && ...
            nominalIsRobust && ...
            monteCarloResult.failureCount == 0 && ...
            diskMetrics.isRobust;

        obj.print_controller_robustness_summary( ...
            controllerIsDeployable, ...
            plantIsStable, ...
            plantHasDirectFeedthrough, ...
            nominalMetrics, ...
            nominalIsRobust, ...
            monteCarloResult, ...
            diskMetrics, ...
            limits);

        controllerCodegenPath = "";
        controllerCodegen = struct( ...
            "numerator", [], ...
            "denominator", [], ...
            "sampleTimeSeconds", []);
        controllerCodeGenerated = false;
        if controllerIsDeployable
            controllerCodegenPath = obj.build_pid_controller_codegen_path( ...
                closedLoopMcuProjectPath);
            controllerCodegen = obj.make_pid_controller_codegen_data(pidController, cfg);
            fprintf("Controller codegen: running MATLAB Coder...\n");
            obj.run_matlab_pid_controller_codegen(controllerCodegen, controllerCodegenPath);
            controllerCodeGenerated = true;

            fprintf("Generated MATLAB Coder PID controller C sources in:\n");
            fprintf("  %s\n", char(controllerCodegenPath));
        else
            warning("ControllerCodegen:RobustnessChecksFailed", ...
                "Skipped PID controller code generation. See controller robustness summary above.");
        end

        result = struct( ...
            "Plant", plant, ...
            "PlantIsStable", plantIsStable, ...
            "PlantHasDirectFeedthrough", plantHasDirectFeedthrough, ...
            "PidController", pidController, ...
            "Loop", loop, ...
            "Limits", limits, ...
            "NominalMetrics", nominalMetrics, ...
            "NominalIsRobust", nominalIsRobust, ...
            "MonteCarloResult", monteCarloResult, ...
            "DiskMetrics", diskMetrics, ...
            "ControllerIsDeployable", controllerIsDeployable, ...
            "ControllerCodeGenerated", controllerCodeGenerated, ...
            "ControllerCodegenPath", controllerCodegenPath, ...
            "ControllerCodegen", controllerCodegen);

        fprintf("Controller diagnostics: plotting figures...\n");
        obj.plot_controller_design_diagnostics(loop);
        end
    end

    methods (Access = private)
        function limits = make_robustness_limits(~)
        limits.minimumGainMarginDb = 6;
        limits.minimumPhaseMarginDeg = 45;
        limits.maximumSensitivityPeak = 2.0;
        limits.diskGainMarginDb = 6;
        limits.diskPhaseMarginDeg = 40;
        end

        function plot_controller_design_diagnostics(~, loop)
        closedLoop = feedback(loop, 1);
        sensitivity = feedback(1, loop);
        complementarySensitivity = feedback(loop, 1);

        figure(Name="Controller Open-Loop Bode Margin", NumberTitle="off");
        margin(loop);
        grid on;
        title("Controller Open-Loop Bode Margin");

        figure(Name="Controller Open-Loop Nyquist Plot", NumberTitle="off");
        nyquist(loop);
        grid on;
        title("Controller Open-Loop Nyquist Plot");

        figure(Name="Closed-Loop Step Response", NumberTitle="off");
        step(closedLoop);
        grid on;
        title("Closed-Loop Step Response");

        figure(Name="Sensitivity Functions", NumberTitle="off");
        bode(sensitivity, complementarySensitivity);
        grid on;
        title("Sensitivity Functions");
        legend("S = 1/(1+L)", "T = L/(1+L)", "Location", "best");
        end

        function print_controller_robustness_summary(obj, ...
                controllerIsDeployable, plantIsStable, plantHasDirectFeedthrough, ...
                nominalMetrics, nominalIsRobust, monteCarloResult, diskMetrics, limits)
        fprintf('\n===================================================\n');
        fprintf('    LINEAR CONTROLLER ROBUSTNESS SUMMARY            \n');
        fprintf('===================================================\n');
        fprintf('Status                    : %s\n', obj.status_marker(controllerIsDeployable));
        fprintf('Results:\n');

        obj.print_result_line( ...
            plantIsStable, ...
            "identified plant is stable", ...
            "plant stability must hold before controller synthesis is trusted");

        obj.print_result_line( ...
            ~plantHasDirectFeedthrough, ...
            "identified plant has physical delay", ...
            obj.build_plant_delay_context(plantHasDirectFeedthrough));

        obj.print_result_line( ...
            nominalIsRobust, ...
            "nominal loop margins", ...
            sprintf( ...
                "closed-loop stable=%s; GM %s (need >= %s), PM %s (need >= %s), Ms %s (need <= %.2f)", ...
                string(nominalMetrics.closedLoopStable), ...
                obj.format_db(nominalMetrics.gainMarginDb), ...
                obj.format_db(limits.minimumGainMarginDb), ...
                obj.format_degrees(nominalMetrics.phaseMarginDeg), ...
                obj.format_degrees(limits.minimumPhaseMarginDeg), ...
                obj.format_unitless(nominalMetrics.sensitivityPeak), ...
                limits.maximumSensitivityPeak));

        obj.print_result_line( ...
            monteCarloResult.failureCount == 0, ...
            "gain-uncertainty Monte Carlo", ...
            sprintf( ...
                "%.0f/%.0f trials violated +/-%.0f%% plant-gain uncertainty; worst GM %s, worst PM %s, worst Ms %s", ...
                monteCarloResult.failureCount, ...
                monteCarloResult.trialCount, ...
                100 * monteCarloResult.tolerance, ...
                obj.format_db(monteCarloResult.worstGainMarginDb), ...
                obj.format_degrees(monteCarloResult.worstPhaseMarginDeg), ...
                obj.format_unitless(monteCarloResult.worstSensitivityPeak)));

        obj.print_result_line( ...
            diskMetrics.isRobust, ...
            "deterministic disk margin", ...
            sprintf( ...
                "simultaneous gain [%s, %s] and phase +/-%s; need at least [-%s, +%s] and +/-%s", ...
                obj.format_db(diskMetrics.gainLowerDb), ...
                obj.format_db(diskMetrics.gainUpperDb), ...
                obj.format_degrees(diskMetrics.phaseMarginDeg), ...
                obj.format_db(limits.diskGainMarginDb), ...
                obj.format_db(limits.diskGainMarginDb), ...
                obj.format_degrees(limits.diskPhaseMarginDeg)));

        fprintf('===================================================\n\n');
        end

        function marker = status_marker(~, checkPassed)
        if checkPassed
            marker = "PASS";
        else
            marker = "FAIL";
        end
        end

        function print_result_line(obj, checkPassed, checkName, context)
        fprintf("  [%s] %s -- %s\n", ...
            obj.status_marker(checkPassed), ...
            char(checkName), ...
            char(context));
        end

        function context = build_plant_delay_context(~, plantHasDirectFeedthrough)
        if plantHasDirectFeedthrough
            context = "direct feedthrough detected; rerun model fitting with causal candidates before generating hardware controller code";
        else
            context = "no direct feedthrough detected in selected plant model";
        end
        end

        function metrics = local_loop_metrics(obj, loop)
        closedLoop = feedback(loop, 1);
        sensitivity = feedback(1, loop);
        [gainMargin, phaseMargin] = margin(loop);

        metrics = struct();
        metrics.closedLoopStable = isstable(closedLoop);
        metrics.gainMarginDb = obj.gain_margin_to_db(gainMargin);
        metrics.phaseMarginDeg = obj.phase_margin_value(phaseMargin);
        metrics.sensitivityPeak = obj.infinity_norm(sensitivity);
        end

        function passes = loop_metrics_pass(~, metrics, limits)
        passes = ...
            metrics.closedLoopStable && ...
            metrics.gainMarginDb >= limits.minimumGainMarginDb && ...
            metrics.phaseMarginDeg >= limits.minimumPhaseMarginDeg && ...
            metrics.sensitivityPeak <= limits.maximumSensitivityPeak;
        end

        function result = evaluate_gain_uncertainty_trials(obj, ...
                plant, pidController, limits, trialCount, tolerance)
        previousRandomState = rng;
        randomStateCleanup = onCleanup(@() rng(previousRandomState));
        rng(1, "twister");
        progressPrintInterval = max(1, floor(trialCount / 5));

        result = struct();
        result.trialCount = trialCount;
        result.tolerance = tolerance;
        result.failureCount = 0;
        result.worstGainMarginDb = Inf;
        result.worstPhaseMarginDeg = Inf;
        result.worstSensitivityPeak = 0;

        for trialIndex = 1:trialCount
            randomFactor = 1 + (2 * rand() - 1) * tolerance;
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

            if ~obj.loop_metrics_pass(randomMetrics, limits)
                result.failureCount = result.failureCount + 1;
            end

            if trialIndex == 1 || ...
                    mod(trialIndex, progressPrintInterval) == 0 || ...
                    trialIndex == trialCount
                fprintf("  Monte Carlo %.0f/%.0f, failures %.0f\n", ...
                    trialIndex, ...
                    trialCount, ...
                    result.failureCount);
            end
        end

        clear randomStateCleanup
        end

        function metrics = local_disk_margin_metrics(obj, loop, limits)
        diskMargin = diskmargin(loop);
        gainMargins = double(diskMargin.GainMargin(:));
        phaseMargins = abs(double(diskMargin.PhaseMargin(:)));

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
            metrics.gainLowerDb <= -limits.diskGainMarginDb && ...
            metrics.gainUpperDb >= limits.diskGainMarginDb && ...
            metrics.phaseMarginDeg >= limits.diskPhaseMarginDeg;
        end

        function hasDirectFeedthrough = has_direct_feedthrough(~, plant)
        [~, ~, ~, directMatrix] = ssdata(ss(plant));
        hasDirectFeedthrough = any(abs(directMatrix(:)) > 1e-9);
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

        function codegenPath = build_pid_controller_codegen_path(obj, closedLoopMcuProjectPath)
        closedLoopMcuProjectPath = obj.resolve_closed_loop_project_path(closedLoopMcuProjectPath);

        if exist(char(closedLoopMcuProjectPath), "dir") ~= 7
            error("ControllerCodegen:MissingClosedLoopProject", ...
                "Closed-loop project path does not exist: %s", ...
                char(closedLoopMcuProjectPath));
        end

        codegenPath = fullfile( ...
            closedLoopMcuProjectPath, ...
            "src", ...
            "generated_pid_controller");
        end

        function closedLoopMcuProjectPath = resolve_closed_loop_project_path(~, closedLoopMcuProjectPath)
        closedLoopMcuProjectPath = strtrim(string(closedLoopMcuProjectPath));
        if strlength(closedLoopMcuProjectPath) == 0
            error("ControllerCodegen:MissingClosedLoopProjectPath", ...
                "closedLoopMCUProject.path is required to generate PID controller code.");
        end

        if startsWith(closedLoopMcuProjectPath, filesep) || contains(closedLoopMcuProjectPath, ":\")
            return
        end

        openLoopRoot = fileparts(mfilename("fullpath"));
        closedLoopMcuProjectPath = fullfile(openLoopRoot, closedLoopMcuProjectPath);
        end

        function controllerCodegen = make_pid_controller_codegen_data(obj, pidController, cfg)
        sampleRateHz = double(cfg.mcu.sampleRateHz);
        obj.validate_finite_scalar(sampleRateHz, "MCU sample rate");
        if sampleRateHz <= 0
            error("ControllerCodegen:InvalidSampleRate", ...
                "MCU sample rate must be greater than zero.");
        end

        sampleTimeSeconds = 1 / sampleRateHz;
        discreteController = obj.make_discrete_controller(pidController, sampleTimeSeconds);
        discreteControllerTf = tf(discreteController);
        [numerator, denominator] = tfdata(discreteControllerTf, "v");

        numerator = double(numerator(:).');
        denominator = double(denominator(:).');
        normalization = denominator(1);

        obj.validate_finite_vector(numerator, "controller numerator");
        obj.validate_finite_vector(denominator, "controller denominator");
        obj.validate_finite_scalar(normalization, "controller denominator leading term");

        if normalization == 0
            error("ControllerCodegen:InvalidDenominator", ...
                "Controller denominator leading term must be nonzero.");
        end

        controllerCodegen = struct();
        controllerCodegen.numerator = single(numerator ./ normalization);
        controllerCodegen.denominator = single(denominator ./ normalization);
        controllerCodegen.sampleTimeSeconds = single(sampleTimeSeconds);

        obj.validate_finite_scalar(controllerCodegen.sampleTimeSeconds, "sample time");
        end

        function discreteController = make_discrete_controller(obj, pidController, sampleTimeSeconds)
        controllerSampleTime = double(pidController.Ts);
        obj.validate_finite_scalar(controllerSampleTime, "controller sample time");

        if controllerSampleTime == 0
            discreteController = c2d(pidController, sampleTimeSeconds, "tustin");
            return
        end

        if controllerSampleTime < 0
            error("ControllerCodegen:InvalidControllerSampleTime", ...
                "Controller sample time must be continuous, fixed discrete, or equal to the MCU sample time.");
        end

        sampleTimeTolerance = max(eps(sampleTimeSeconds), 1e-12);
        if abs(controllerSampleTime - sampleTimeSeconds) <= sampleTimeTolerance
            discreteController = pidController;
            return
        end

        discreteController = d2d(pidController, sampleTimeSeconds, "tustin");
        end

        function validate_finite_scalar(~, value, valueName)
        if ~isscalar(value) || ~isfinite(value)
            error("ControllerCodegen:InvalidNumericValue", ...
                "%s must be a finite scalar.", ...
                char(valueName));
        end
        end

        function validate_finite_vector(~, values, valueName)
        if isempty(values) || any(~isfinite(values))
            error("ControllerCodegen:InvalidNumericVector", ...
                "%s must contain finite values.", ...
                char(valueName));
        end
        end

        function run_matlab_pid_controller_codegen(obj, controllerCodegen, codegenPath)
        if exist(char(codegenPath), "dir") ~= 7
            mkdir(char(codegenPath));
        else
            rmdir(char(codegenPath), "s");
            mkdir(char(codegenPath));
        end

        entryPointFolder = obj.write_codegen_entry_point_source();
        previousPath = path;
        pathCleanup = onCleanup(@() path(previousPath));
        folderCleanup = onCleanup(@() obj.remove_codegen_work_folder(entryPointFolder));
        addpath(char(entryPointFolder));

        coderCfg = coder.config("lib");
        coderCfg.TargetLang = "C";
        coderCfg.GenCodeOnly = true;
        coderCfg.GenerateExampleMain = "DoNotGenerate";
        coderCfg.HardwareImplementation.ProdHWDeviceType = ...
            "Generic->32-bit Embedded Processor";
        coderCfg.HardwareImplementation.TargetHWDeviceType = ...
            "Generic->32-bit Embedded Processor";

        codegen( ...
            "-config", ...
            coderCfg, ...
            "pid_controller_codegen_step", ...
            "-args", ...
            { ...
            single(0), ...
            single(0), ...
            coder.Constant(controllerCodegen.numerator), ...
            coder.Constant(controllerCodegen.denominator) ...
            }, ...
            "-d", ...
            char(codegenPath));

        obj.remove_codegen_host_interface_artifacts(codegenPath);

        clear pathCleanup folderCleanup
        end

        function entryPointFolder = write_codegen_entry_point_source(~)
        entryPointFolder = string(tempname);
        mkdir(char(entryPointFolder));

        entryPointPath = fullfile(entryPointFolder, "pid_controller_codegen_step.m");
        fileId = fopen(char(entryPointPath), "w");
        if fileId < 0
            error("ControllerCodegen:EntryPointOpenFailed", ...
                "Could not create temporary MATLAB Coder entry point: %s", ...
                char(entryPointPath));
        end

        cleanup = onCleanup(@() fclose(fileId));
        sourceLines = [
            "function output = pid_controller_codegen_step( ..."
            "    reference, velocity, numerator, denominator)"
            "%#codegen"
            "errorSignal = reference - velocity;"
            ""
            "persistent controllerState"
            "stateLength = max(numel(numerator), numel(denominator)) - 1;"
            "if isempty(controllerState)"
            "    controllerState = zeros(stateLength, 1, ""like"", errorSignal);"
            "end"
            ""
            "[rawOutput, controllerState] = filter( ..."
            "    numerator, ..."
            "    denominator, ..."
            "    errorSignal, ..."
            "    controllerState);"
            ""
            "output = rawOutput;"
            "end"
            ];

        for lineIndex = 1:numel(sourceLines)
            fprintf(fileId, "%s\n", char(sourceLines(lineIndex)));
        end

        clear cleanup
        end

        function remove_codegen_work_folder(~, workFolder)
        if exist(char(workFolder), "dir") == 7
            rmdir(char(workFolder), "s");
        end
        end

        function remove_codegen_host_interface_artifacts(~, codegenPath)
        hostArtifactPaths = [
            fullfile(codegenPath, "examples")
            fullfile(codegenPath, "interface")
            ];

        for artifactIndex = 1:numel(hostArtifactPaths)
            artifactPath = hostArtifactPaths(artifactIndex);
            if exist(char(artifactPath), "dir") == 7
                rmdir(char(artifactPath), "s");
            end
        end
        end
    end
end
