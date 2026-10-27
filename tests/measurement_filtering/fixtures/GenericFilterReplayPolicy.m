classdef GenericFilterReplayPolicy < measurement_filtering.MeasurementFilterDesignPolicy
    % Synthetic voltage records, with no plant config or angle channel.
    properties (Access = private)
        Output
        SampleRate
        NoiseLimits
    end
    methods
        function obj = GenericFilterReplayPolicy(output, sampleRate, limits)
        obj.Output = output;
        obj.SampleRate = sampleRate;
        obj.NoiseLimits = limits;
        end
        function evidence = prepare(obj)
        evidence = struct('RawOutput', obj.Output, 'Assessment', obj.assess(obj.Output), ...
            'Description', "synthetic voltage records");
        end
        function assessment = assess(obj, output)
        time = (0:numel(output)-1).'/obj.SampleRate;
        count = numel(output)/4;
        stats = cell(4, 1);
        for index = 1:4
            indices = (index-1)*count+(1:count);
            stats{index} = NoiseProfileAnalysis.analyze_window(time(indices), output(indices), obj.SampleRate, 2);
        end
        cfg = struct('mcu', struct('sampleRateHz', obj.SampleRate), ...
            'validation', struct('noiseProfile', obj.NoiseLimits));
        assessment = NoiseProfileAnalysis.assess_signal(cfg, output, vertcat(stats{:}), stats{end}.Spectrum);
        assessment.Checks.SteadyStateEstablished = true;
        assessment.Spectrum = stats{end}.Spectrum;
        assessment.WindowSummary = table(cellfun(@(s) s.RmsNoise, stats(2:end)), ...
            cellfun(@(s) s.Spectrum.SegmentInBandRms, stats(2:end)), ...
            'VariableNames', {'RmsNoise', 'InBandRmsNoise'});
        assessment.WindowsResolved = all(cellfun(@(s) s.Spectrum.SpectralBandResolved, stats(2:end)));
        end
    end
end
