classdef FixedNotchFilterStrategy < measurement_filtering.strategies.MeasurementFilterStrategy
    methods
        function candidates = generate(obj, context)
        candidates = measurement_filtering.MeasurementFilterCandidate.empty();
        frequencyHz = context.Spectrum.FrequencyHz(:);
        powerDensity = context.Spectrum.MeanPowerDensity(:);
        peakIndices = obj.local_peak_indices(powerDensity);
        outsideUsefulBand = frequencyHz(peakIndices) > ...
            context.UsefulFrequencyBandHz(2) | ...
            frequencyHz(peakIndices) < context.UsefulFrequencyBandHz(1);
        peakIndices = peakIndices(outsideUsefulBand);
        [~, order] = sort(powerDensity(peakIndices), "descend");
        peakIndices = peakIndices(order(1:min( ...
            context.MaximumNotchCandidateCount, numel(order))));

        for peakIndex = reshape(peakIndices, 1, [])
            centerHz = frequencyHz(peakIndex);
            bandwidthHz = obj.estimate_peak_bandwidth( ...
                frequencyHz, powerDensity, peakIndex);
            qualityFactor = centerHz / bandwidthHz;
            candidates(end + 1) = measurement_filtering.MeasurementFilterCandidate.make( ...
                "fixed-notch", ...
                sprintf("notch %.4g Hz Q=%.3g", centerHz, qualityFactor), ...
                measurement_filtering.DigitalFilterMath.notch_section( ...
                    centerHz, qualityFactor, context.SampleRateHz)); %#ok<AGROW>
        end
        end
    end

    methods (Access = private)
        function indices = local_peak_indices(~, values)
        if numel(values) < 3
            indices = zeros(0, 1);
            return
        end
        indices = find(values(2:end - 1) > values(1:end - 2) & ...
            values(2:end - 1) >= values(3:end)) + 1;
        end

        function bandwidthHz = estimate_peak_bandwidth(~, ...
                frequencyHz, powerDensity, peakIndex)
        halfPower = powerDensity(peakIndex) / 2;
        lowerIndex = peakIndex;
        while lowerIndex > 1 && powerDensity(lowerIndex) >= halfPower
            lowerIndex = lowerIndex - 1;
        end
        upperIndex = peakIndex;
        while upperIndex < numel(powerDensity) && ...
                powerDensity(upperIndex) >= halfPower
            upperIndex = upperIndex + 1;
        end
        bandwidthHz = max( ...
            frequencyHz(upperIndex) - frequencyHz(lowerIndex), ...
            median(diff(frequencyHz)));
        end
    end
end
