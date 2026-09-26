classdef DigitalFilterMath
    methods (Static)
        function section = low_pass_section(cutoffHz, sampleRateHz)
        sections = measurement_filtering.DigitalFilterMath.low_pass_sections( ...
            cutoffHz, sampleRateHz, 2);
        section = sections(1, :);
        end

        function sections = low_pass_sections(cutoffHz, sampleRateHz, order)
        sectionCount = order / 2;
        sections = zeros(sectionCount, 5);
        transformScale = 2 * sampleRateHz;
        prewarpedCutoff = transformScale * tan(pi * cutoffHz / sampleRateHz);
        for sectionIndex = 1:sectionCount
            qualityFactor = 1 / (2 * sin( ...
                (2 * sectionIndex - 1) * pi / (2 * order)));
            damping = prewarpedCutoff / qualityFactor;
            denominatorScale = transformScale ^ 2 + ...
                damping * transformScale + prewarpedCutoff ^ 2;
            denominatorFirst = 2 * (prewarpedCutoff ^ 2 - transformScale ^ 2);
            denominatorSecond = transformScale ^ 2 - ...
                damping * transformScale + prewarpedCutoff ^ 2;
            sections(sectionIndex, :) = [ ...
                prewarpedCutoff ^ 2, ...
                2 * prewarpedCutoff ^ 2, ...
                prewarpedCutoff ^ 2, ...
                denominatorFirst, denominatorSecond] / denominatorScale;
        end
        end

        function section = high_pass_section(cutoffHz, sampleRateHz)
        omega = 2 * pi * cutoffHz / sampleRateHz;
        cosine = cos(omega);
        alpha = sin(omega) / sqrt(2);
        denominator = 1 + alpha;
        section = [(1 + cosine) / (2 * denominator), ...
            -(1 + cosine) / denominator, ...
            (1 + cosine) / (2 * denominator), ...
            -2 * cosine / denominator, (1 - alpha) / denominator];
        end

        function section = notch_section(centerHz, qualityFactor, sampleRateHz)
        omega = 2 * pi * centerHz / sampleRateHz;
        cosine = cos(omega);
        alpha = sin(omega) / (2 * qualityFactor);
        denominator = 1 + alpha;
        section = [1 / denominator, -2 * cosine / denominator, ...
            1 / denominator, -2 * cosine / denominator, ...
            (1 - alpha) / denominator];
        end

        function response = frequency_response(sections, frequencyHz, sampleRateHz)
        response = ones(size(frequencyHz));
        delay = exp(-1i * 2 * pi * frequencyHz / sampleRateHz);
        for sectionIndex = 1:size(sections, 1)
            section = sections(sectionIndex, :);
            response = response .* ...
                (section(1) + section(2) .* delay + section(3) .* delay .^ 2) ./ ...
                (1 + section(4) .* delay + section(5) .* delay .^ 2);
        end
        end

        function output = apply_sections(sections, input)
        output = input(:);
        for sectionIndex = 1:size(sections, 1)
            section = sections(sectionIndex, :);
            output = filter( ...
                section(1:3), ...
                [1, section(4:5)], ...
                output);
        end
        end
    end
end
