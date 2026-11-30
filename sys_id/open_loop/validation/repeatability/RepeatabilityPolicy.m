classdef (Abstract) RepeatabilityPolicy
    methods
        function seconds = repeatability_duration_seconds(~,cfg,timing)
        sampleTime = 1/cfg.mcu.sampleRateHz;
        duration = signals.IdentificationInput.identification_phase_duration_seconds(timing.FrequencyReferenceHz);
        seconds = numel(0:sampleTime:duration-sampleTime)*sampleTime;
        end

        function seconds = repeatability_recovery_seconds(~,~,timing)
        seconds = timing.RecoverySeconds;
        end

        function qualification = qualify_repeatability(~,cfg,outputs,~)
        count = size(outputs,2);
        assert(count>1,'Repeatability:InsufficientRuns','Repeated real hardware runs are required.');
        fits = zeros(count,1);
        for run = 1:count
            measured = outputs(:,run);
            reference = mean(outputs(:,setdiff(1:count,run)),2);
            fits(run) = 100*(1-norm(measured-reference)/norm(measured-mean(measured)));
        end
        minimumFit = cfg.identification.modelSelection.minimumValidationFitPercent;
        qualification = struct('Passed',all(isfinite(fits)) && all(fits>=minimumFit), ...
            'FitPercentByExperiment',fits,'MinimumFitPercent',min(fits), ...
            'RequiredFitPercent',minimumFit,'Message',string(sprintf( ...
            'Repeatability: worst leave-one-run-out fit %.2f%%; required %.2f%% before identification.', ...
            min(fits),minimumFit)));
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
