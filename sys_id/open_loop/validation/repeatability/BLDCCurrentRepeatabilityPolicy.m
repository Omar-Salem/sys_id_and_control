classdef BLDCCurrentRepeatabilityPolicy < TwoToneRepeatabilityPolicy
    properties (Constant)
        MaximumDeviationPercent = 6
    end
    methods
        function obj=BLDCCurrentRepeatabilityPolicy(upperCommand,resetCommand,lowerCommand)
        obj@TwoToneRepeatabilityPolicy(upperCommand,resetCommand,lowerCommand);
        end

        function qualification=qualify_repeatability(~,~,report)
        metrics=report.Metrics;
        values=[metrics.RepeatabilityNoisePercent,metrics.WorstRunDeviationP95Percent];
        qualification=struct('Passed',all(isfinite(values)) && ...
            all(values<=BLDCCurrentRepeatabilityPolicy.MaximumDeviationPercent), ...
            'Message',"BLDC current repeatability uses the measured response-span limits.");
        end
    end
end
