classdef (Abstract) RepeatabilityPolicy
    methods
        function diagnostics = repeatability_diagnostics(~,~,~)
        diagnostics = [];
        end

        function seconds = repeatability_duration_seconds(~,cfg,timing)
        sampleTime = 1/cfg.mcu.sampleRateHz;
        duration = signals.IdentificationInput.identification_phase_duration_seconds(timing.FrequencyReferenceHz);
        seconds = numel(0:sampleTime:duration-sampleTime)*sampleTime;
        end

        function seconds = repeatability_recovery_seconds(~,~,timing)
        seconds = timing.RecoverySeconds;
        end

        function percent = maximum_deviation_percent(~)
        percent = RepeatabilityAnalysis.MaximumDeviationPercent;
        end

        function qualification = qualify_repeatability(obj,cfg,report)
        metrics = report.Metrics;
        qualification = RepeatabilityPolicy.qualify_fit(report.OutputMatrix, ...
            cfg.identification.modelSelection.minimumValidationFitPercent);
        deviations = [metrics.RepeatabilityNoisePercent,metrics.WorstRunDeviationP95Percent];
        limits = [RepeatabilityAnalysis.MaximumDeviationPercent,obj.maximum_deviation_percent()];
        qualification.Method = "TrajectoryRepeatability";
        qualification.Passed = qualification.Passed && all(isfinite(deviations)) && all(deviations<=limits);
        qualification.Message = qualification.Message + string(sprintf( ...
            ' Trajectory noise %.2f%% and worst deviation %.2f%% (limit %.2f%%).',deviations,limits(2)));
        end
    end
    methods (Static)
        function qualification = qualify_fit(outputs,minimumFit)
        count = size(outputs,2);
        assert(count>1,'Repeatability:InsufficientRuns','Repeated real hardware runs are required.');
        fits = zeros(count,1);
        for run = 1:count
            measured = outputs(:,run);
            reference = mean(outputs(:,setdiff(1:count,run)),2);
            fits(run) = 100*(1-norm(measured-reference)/norm(measured-mean(measured)));
        end
        qualification = struct('Passed',all(isfinite(fits)) && all(fits>=minimumFit), ...
            'FitPercentByExperiment',fits,'MinimumFitPercent',min(fits), ...
            'RequiredFitPercent',minimumFit,'Message',string(sprintf( ...
            'Worst leave-one-run-out fit %.2f%%; required %.2f%%.',min(fits),minimumFit)));
        end
    end
    methods (Abstract)
        output = prepare_output(obj, output)
        activeInput = active_input(obj, cfg, tSeconds, timing, sampleRateHz)
        resetCommand = reset_command(obj, cfg)
        name = profile_name(obj)
        description = profile_description(obj)
    end

end
