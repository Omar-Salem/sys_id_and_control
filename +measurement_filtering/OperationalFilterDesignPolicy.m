classdef OperationalFilterDesignPolicy < measurement_filtering.MeasurementFilterDesignPolicy
    % Combine steady evidence with repeated, unaligned operational responses.
    properties (Access = private)
        SteadyPolicy
        DynamicCapture
        RawColumn
        RecordLengths
        NoiseLimit
    end
    methods
        function obj = OperationalFilterDesignPolicy(steadyPolicy, dynamicCapture, rawColumn, noiseLimit)
        validateattributes(rawColumn, {'numeric'}, {'scalar', 'integer', 'positive'});
        validateattributes(noiseLimit, {'numeric'}, {'scalar', 'finite', 'positive'});
        obj.SteadyPolicy = steadyPolicy;
        obj.DynamicCapture = dynamicCapture;
        obj.RawColumn = rawColumn;
        obj.NoiseLimit = noiseLimit;
        steady = steadyPolicy.prepare();
        obj.RecordLengths = [numel(steady.RawOutput); ...
            cellfun(@(run) size(run.y, 1), dynamicCapture.RawRuns(:))];
        end

        function evidence = prepare(obj)
        evidence = obj.SteadyPolicy.prepare();
        evidence.Description = evidence.Description + " and repeated dynamic operating captures";
        records = cellfun(@(run) double(run.y(:, obj.RawColumn)), ...
            obj.DynamicCapture.RawRuns(:), 'UniformOutput', false);
        evidence.RawOutput = vertcat(evidence.RawOutput, records{:});
        evidence.Assessment = obj.combine(evidence.Assessment, obj.DynamicCapture.OutputMatrix);
        end

        function output = replay(obj, sos, input)
        % Each complete acquisition starts with its own constant-input reset.
        output = zeros(size(input));
        last = 0;
        for count = obj.RecordLengths.'
            indices = last+(1:count);
            output(indices) = measurement_filtering.MeasurementFilterDesigner.apply_filter(sos, input(indices));
            last = last+count;
        end
        end

        function assessment = assess(obj, output)
        assessment = obj.SteadyPolicy.assess(output(1:obj.RecordLengths(1)));
        responses = zeros(size(obj.DynamicCapture.OutputMatrix));
        last = obj.RecordLengths(1);
        activeIndices = obj.DynamicCapture.ActiveIndices;
        for index = 1:size(responses, 2)
            responses(:, index) = output(last+activeIndices);
            last = last+obj.RecordLengths(index+1);
        end
        assessment = obj.combine(assessment, responses);
        end

        function value = operational_noise_utilization(obj, assessment)
        value = assessment.DynamicMetrics.NoiseRatio / obj.NoiseLimit;
        if ~isfinite(value)
            value = Inf;
        end
        end
    end
    methods (Access = private)
        function assessment = combine(obj, assessment, responses)
        metrics = measurement_filtering.OperationalNoiseAnalysis.measure(responses);
        assessment.DynamicMetrics = metrics;
        assessment.Checks.DynamicNoiseClean = all(isfinite(responses), 'all') && ...
            isfinite(metrics.NoiseRatio) && ...
            metrics.NoiseRatio <= obj.NoiseLimit;
        assessment.SignalIsClean = assessment.SignalIsClean && assessment.Checks.DynamicNoiseClean;
        % Relative response variation is diagnostic, not proof of sensor noise.
        % Include its spectrum so moving-operation vibration can propose notches.
        fs = obj.DynamicCapture.SampleRateHz;
        residual = responses-median(responses, 2);
        [power, frequency] = pwelch(residual, [], [], [], fs);
        spectrum = assessment.Spectrum;
        dynamicPower = interp1(frequency, mean(power, 2), spectrum.FrequencyHz, 'linear', 0);
        assessment.Spectrum.MeanPowerDensity = max(spectrum.MeanPowerDensity(:), dynamicPower(:));
        assessment.Spectrum.FrequencyResolutionHz = max(spectrum.FrequencyResolutionHz, frequency(2)-frequency(1));
        end
    end
end
