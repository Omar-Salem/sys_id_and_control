classdef (Abstract) MeasurementFilterDesignPolicy
    % prepare returns RawOutput, Description and its operational Assessment. assess replays
    % a proposed output on the same evidence and returns the shared contract:
    % Checks, SignalIsClean, Metrics, Spectrum, WindowSummary (RmsNoise/InBandRmsNoise in output units), WindowsResolved.
    methods
        function output = replay(~, sos, input)
        output = measurement_filtering.MeasurementFilterDesigner.apply_filter(sos, input);
        end

        function value = operational_noise_utilization(~, ~)
        value = NaN;
        end
    end
    methods (Abstract)
        evidence = prepare(obj)
        assessment = assess(obj, output)
    end
end
