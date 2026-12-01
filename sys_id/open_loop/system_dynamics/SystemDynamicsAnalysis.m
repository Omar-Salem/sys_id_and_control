classdef SystemDynamicsAnalysis
    properties (Access = private)
        Config
        Fitter
    end

    methods
        function obj = SystemDynamicsAnalysis(cfg, fitter)
        arguments
            cfg
            fitter (1,1) function_handle
        end
        obj.Config = cfg;
        obj.Fitter = fitter;
        end

        function result = run(obj, dataset)
        result = obj.Fitter(dataset);
        result.RawRun = dataset.RawRun;
        result.MeasuredInput = dataset.RawRun.u;
        result.SampleTimeSeconds = dataset.SampleTimeSeconds;

        fprintf('\nFitted plant dynamics (%s):\n', result.ModelName);
        disp(result.Model);
        fprintf('Fit quality:\n');
        quality = result.FitQuality;
        for name = string(fieldnames(quality)).'
            value = quality.(name);
            if isnumeric(value)
                quality.(name) = string(arrayfun(@reporting.NumberText.format_readably, ...
                    value,'UniformOutput',false));
            end
        end
        disp(quality);
        obj.plot_fit(result);
        obj.plot_diagnostics(result);
        end

        function result = run_candidate(obj, plan, acquisition)
        assert(plan.CandidateCount == 1, 'SystemDynamics:ExpectedSingleCandidate', ...
            'System dynamics analysis requires exactly one planned probe.');
        result = obj.run(acquisition.run_candidate(plan, 1));
        end
    end

    methods (Access = private)
        function plot_fit(obj, result)
        cfg = obj.Config;
        figure('Name', sprintf('%s Curve Fit Explorer', result.ModelName), 'NumberTitle', 'off');
        yyaxis left;
        measured = plot(result.TimeSeconds, result.Output, 'r', 'LineWidth', 0.8);
        hold on;
        fitted = plot(result.TimeSeconds, result.FittedOutput, '--', ...
            'Color', measured.Color, 'LineWidth', 2);
        set(gca,'YColor',measured.Color);
        ylabel(sprintf('%s (%s)', config.SignalConfig.primary_output_name(cfg), ...
            config.SignalConfig.primary_output_units(cfg)));
        yyaxis right;
        applied = stairs(result.TimeSeconds, result.MeasuredInput, 'b', 'LineWidth', 1);
        set(gca,'YColor',applied.Color);
        ylabel(sprintf('%s (%s)', config.SignalConfig.primary_input_name(cfg), ...
            config.SignalConfig.primary_input_units(cfg)));
        title(sprintf('Plant %s Probe Fit', result.ModelName));
        xlabel('Time (seconds)');
        grid on;
        legend([measured, fitted, applied], 'Filtered output', 'Fitted response', ...
            'Applied input', 'Location', 'best');
        end

        function plot_diagnostics(obj, result)
        units = config.SignalConfig.primary_output_units(obj.Config);
        figure('Name', sprintf('%s Probe Diagnostics', result.ModelName), 'NumberTitle', 'off');
        tiledlayout(2, 1);
        nexttile;
        plot(result.TimeSeconds, result.Residual, 'LineWidth', 0.8);
        yline(0, ':');
        title('Residual vs time');
        xlabel('Time (seconds)');
        ylabel(sprintf('Residual (%s)', units));
        grid on;
        nexttile;
        histogram(result.Residual);
        title('Residual distribution');
        xlabel(sprintf('Residual (%s)', units));
        ylabel('Sample count');
        grid on;
        end
    end
end
