classdef LowPassFilterStrategy < measurement_filtering.strategies.MeasurementFilterStrategy
    properties (Constant, Access = private)
        MinimumCutoffToUsefulBandRatio = 3
    end

    methods
        function candidates = generate(~, context)
        candidates = measurement_filtering.MeasurementFilterCandidate.empty();
        maximumCutoffHz = context.NyquistGuardFraction * ...
            context.SampleRateHz / 2;
        minimumCutoffHz = ...
            measurement_filtering.strategies.LowPassFilterStrategy.minimum_cutoff_frequency( ...
            context.UsefulFrequencyBandHz(2));
        if minimumCutoffHz >= maximumCutoffHz
            return
        end

        cutoffCandidates = logspace( ...
            log10(minimumCutoffHz), ...
            log10(maximumCutoffHz), ...
            context.LowPassCandidateCount);
        for cutoffHz = cutoffCandidates
            candidates(end + 1) = measurement_filtering.MeasurementFilterCandidate.make( ...
                "low-pass", ...
                sprintf("low-pass %.4g Hz", cutoffHz), ...
                measurement_filtering.DigitalFilterMath.low_pass_section( ...
                    cutoffHz, context.SampleRateHz)); %#ok<AGROW>
        end
        end
    end

    methods (Static)
        function cutoffHz = minimum_cutoff_frequency(usefulBandUpperHz)
        cutoffHz = measurement_filtering.strategies.LowPassFilterStrategy.MinimumCutoffToUsefulBandRatio * ...
            max(usefulBandUpperHz, eps);
        end
    end
end
