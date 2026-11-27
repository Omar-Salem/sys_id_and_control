classdef SystemDynamicsAnalysis
    properties (Access = private)
        Config
        Fitter
    end

    methods
        function obj = SystemDynamicsAnalysis(cfg, fitter)
        arguments
            cfg
            fitter = FopdtStepResponseFitter()
        end

        obj.Config = cfg;
        obj.Fitter = fitter;
        end

        function result = run(obj, dataset)
        SystemDynamicsAnalysis.validate_dataset(dataset);
        inputTiming = dataset.InputTiming;
        fitResult = obj.Fitter.run( ...
            dataset.RawRun, ...
            dataset.CommandDelta, ...
            inputTiming.StepStartTimeSeconds, ...
            inputTiming.StepDurationSeconds, ...
            dataset.SampleTimeSeconds);
        result = obj.build_result(dataset, fitResult);

        obj.print_summary(obj.Config, result);
        obj.plot_fit(obj.Config, result);
        obj.plot_diagnostics(obj.Config, result);
        end

        function result = run_candidate(obj, plan, acquisition)
        if plan.CandidateCount ~= 1
            error("SystemDynamics:ExpectedSingleCandidate", ...
                "System dynamics analysis requires exactly one planned step command.");
        end

        dataset = acquisition.run_candidate(plan, 1);
        result = obj.run(dataset);
        end
    end

    methods (Access = private)
        function result = build_result(~, dataset, fitResult)
        responseScale = max(abs(fitResult.YDelta), eps);
        inputTiming = dataset.InputTiming;
        rawRun = dataset.RawRun;

        result = fitResult;
        result.RawRun = rawRun;
        result.MeasuredInput = rawRun.u(:);
        result.BaselineCommand = dataset.BaselineCommand;
        result.StepCommand = dataset.StepCommand;
        result.CommandDelta = dataset.CommandDelta;
        result.SampleTimeSeconds = dataset.SampleTimeSeconds;
        result.TotalDuration = inputTiming.TotalDurationSeconds;
        result.StepStartTime = inputTiming.StepStartTimeSeconds;
        result.StepDuration = inputTiming.StepDurationSeconds;
        result.NormalizedOutput = (fitResult.Output - fitResult.YInitial) / responseScale;
        result.NormalizedFit = (fitResult.FittedOutput - fitResult.YInitial) / responseScale;
        result.NormalizedInput = (rawRun.u(:) - dataset.BaselineCommand) / dataset.CommandDelta;
        end

        function print_summary(~, cfg, result)
        fprintf('\nFitted plant dynamics (%s):\n', result.ModelName);
        fprintf('  gain       : %.4f %s per %s\n', ...
            result.Gain, ...
            char(string(config.SignalConfig.primary_output_units(cfg))), ...
            char(string(config.SignalConfig.primary_input_units(cfg))));
        fprintf('  inputDelay : %.4f s\n', result.InputDelay);
        fprintf('  time scale : %.4f s\n', result.Tau);
        fprintf('  settling   : %.4f s\n', result.SettlingTime);
        fprintf('  response frequency reference: %.2f Hz\n', result.BandwidthHz);
        fprintf('  frequency reference %.0f%% conditional bounds: %.2f to %.2f Hz\n', ...
            100 * result.ConfidenceLevel, ...
            result.BandwidthLowerConfidenceHz, ...
            result.BandwidthUpperConfidenceHz);
        fprintf('Fit quality:\n');
        if isinf(result.FitQuality.ResponseSnr)
            fprintf('  response SNR    : Inf (baseline noise below numerical resolution)\n');
        else
            fprintf('  response SNR    : %.2fx\n', result.FitQuality.ResponseSnr);
        end
        fprintf('  R-squared       : %.4f\n', result.FitQuality.RSquared);
        fprintf('  normalized RMSE : %.4f\n', result.FitQuality.NormalizedRmse);
        fprintf('  tau samples     : %.2f\n', result.FitQuality.TauSampleCount);
        fprintf('  tau coverage    : %.2fx\n\n', result.FitQuality.TauCoverage);
        end

        function plot_fit(obj, cfg, result)
        figure('Name', sprintf('%s Curve Fit Explorer', result.ModelName), 'NumberTitle', 'off');

        yyaxis left;
        rawOutputLine = plot( ...
            result.TimeSeconds, ...
            result.Output, ...
            'Color', ...
            [0.7 0.7 0.7], ...
            'LineWidth', ...
            0.8);
        hold on;
        fitLine = plot(result.TimeSeconds, result.FittedOutput, 'r', 'LineWidth', 2.5);

        delayEndTime = result.StepStartTime + result.InputDelay;
        delayMarker = plot( ...
            delayEndTime, ...
            result.YInitial, ...
            'ro', ...
            'MarkerFaceColor', ...
            'r', ...
            'MarkerSize', ...
            8);
        xline(result.StepStartTime, '--', 'Step Sent');
        xline(delayEndTime, '-', 'Fitted InputDelay End');
        xline(delayEndTime + result.Tau, '--g', 'Fitted Tau Marker');
        ylabel(obj.build_output_label(cfg));

        yyaxis right;
        inputLine = stairs( ...
            result.TimeSeconds, ...
            result.MeasuredInput, ...
            'b', ...
            'LineWidth', ...
            1.2);
        ylabel(obj.build_input_label(cfg));

        title(sprintf('Plant %s Parameter Fit', result.ModelName));
        xlabel('Time (seconds)');
        grid on;
        legend([rawOutputLine, fitLine, delayMarker, inputLine], ...
            'Filtered Output Data', ...
            sprintf('Fitted %s Response', result.ModelName), ...
            'Fitted Delay Start', ...
            'Applied Input', ...
            'Location', ...
            'best');
        end

        function plot_diagnostics(~, cfg, result)
        figure('Name', sprintf('%s Step Response Diagnostics', result.ModelName), 'NumberTitle', 'off');
        tiledlayout(3, 1);

        nexttile;
        plot( ...
            result.TimeSeconds, ...
            result.NormalizedOutput, ...
            'Color', ...
            [0.7 0.7 0.7], ...
            'LineWidth', ...
            0.8);
        hold on;
        plot(result.TimeSeconds, result.NormalizedFit, 'r', 'LineWidth', 2.0);
        stairs(result.TimeSeconds, result.NormalizedInput, 'b', 'LineWidth', 1.0);
        xline(result.StepStartTime, '--', 'Step Sent');
        title('Normalized Step Response');
        ylabel('Normalized value');
        grid on;
        legend('Output', sprintf('%s Fit', result.ModelName), 'Input', 'Location', 'best');

        nexttile;
        plot(result.TimeSeconds, result.Residual, 'LineWidth', 0.8);
        yline(0, ':');
        title(sprintf('%s Residual vs Time', result.ModelName));
        ylabel(sprintf('Residual (%s)', char(string(config.SignalConfig.primary_output_units(cfg)))));
        grid on;

        nexttile;
        histogram(result.Residual);
        title(sprintf('%s Residual Distribution', result.ModelName));
        xlabel(sprintf('Residual (%s)', char(string(config.SignalConfig.primary_output_units(cfg)))));
        ylabel('Sample count');
        grid on;
        end

        function label = build_input_label(~, cfg)
        label = sprintf( ...
            '%s (%s)', ...
            char(string(config.SignalConfig.primary_input_name(cfg))), ...
            char(string(config.SignalConfig.primary_input_units(cfg))));
        end

        function label = build_output_label(~, cfg)
        label = sprintf( ...
            '%s (%s)', ...
            char(string(config.SignalConfig.primary_output_name(cfg))), ...
            char(string(config.SignalConfig.primary_output_units(cfg))));
        end
    end

    methods (Static, Access = private)
        function validate_dataset(dataset)
        requiredFields = [
            "RawRun"
            "BaselineCommand"
            "StepCommand"
            "CommandDelta"
            "SampleTimeSeconds"
            "InputTiming"
        ];
        actualFields = string(fieldnames(dataset));
        missingFields = setdiff(requiredFields, actualFields);

        if isempty(missingFields)
            return
        end

        error("SystemDynamics:InvalidDataset", ...
            "System dynamics dataset is missing field %s.", ...
            missingFields(1));
        end
    end
end
