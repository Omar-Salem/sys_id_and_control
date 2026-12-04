classdef TwoToneRepeatabilityPolicy < RepeatabilityPolicy
    properties (Constant)
        ActiveDurationSeconds = 5
    end

    properties (Access=private)
        UpperCommand
        ResetCommand
        LowerCommand
    end
    methods
        function seconds = repeatability_duration_seconds(~,~,~)
        seconds = TwoToneRepeatabilityPolicy.ActiveDurationSeconds;
        end

        function qualification = qualify_repeatability(~,~,report)
        metrics = report.Metrics;
        limit = RepeatabilityAnalysis.MaximumDeviationPercent;
        values = [metrics.RepeatabilityNoisePercent,metrics.WorstRunDeviationP95Percent];
        qualification = struct('Passed',all(isfinite(values)) && all(values<=limit), ...
            'Message',"Calibration repeatability uses the measured response-span limits.");
        end

        function output = prepare_output(~, output)
        end

        function obj = TwoToneRepeatabilityPolicy(upperCommand,resetCommand,lowerCommand)
        arguments
            upperCommand
            resetCommand (1,1) double {mustBeFinite}
            lowerCommand
        end
        if ~isempty(upperCommand)
            validateattributes(upperCommand,{'numeric'},{'scalar','finite'});
        end
        obj.UpperCommand=upperCommand;
        obj.ResetCommand=resetCommand;
        if ~isempty(lowerCommand)
            validateattributes(lowerCommand,{'numeric'},{'scalar','finite'});
        end
        obj.LowerCommand=lowerCommand;
        end

        function name = profile_name(obj)
        name="FULL-RANGE TWO-TONE";
        if ~isempty(obj.UpperCommand), name="BOUNDED TWO-TONE"; end
        if ~isempty(obj.LowerCommand), name="POWERED TWO-TONE"; end
        end

        function description = profile_description(~)
        description="Continuous two-tone command across selected bounds; frequencies scale with fitted plant bandwidth.";
        end

        function activeInput = active_input(obj,cfg,tSeconds,timing,sampleRateHz)
        limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        assert(isequal(size(limits),[1 2]),'Repeatability:InvalidCommandRange', ...
            'One actuator is required for a two-tone repeatability profile.');
        upper=limits(2);
        lower=limits(1);
        if ~isempty(obj.UpperCommand), upper=obj.UpperCommand; end
        if ~isempty(obj.LowerCommand), lower=obj.LowerCommand; end
        assert(lower>=limits(1) && upper>lower && upper<=limits(2) && ...
            obj.ResetCommand>=limits(1) && obj.ResetCommand<=limits(2), ...
            'Repeatability:InvalidCommandRange','Excitation bounds and reset must lie within configured actuator limits.');
        activeInput=signals.TwoToneInput.bounded( ...
            cfg,tSeconds,timing.FrequencyReferenceHz,sampleRateHz,lower,upper);
        end

        function command = reset_command(obj,~)
        command=obj.ResetCommand;
        end
    end
end
