classdef DcMotorPositionNoiseProfilePolicy < NoiseProfilePolicy
    methods
        function references = noise_references(~,dynamics)
        references = struct('RecoverySeconds',dynamics.TransientDecaySeconds, ...
            'FrequencyUpperHz',dynamics.FrequencyUpperConfidenceHz);
        end

        function span = noise_response_span(~,~,dynamics)
        span = range(dynamics.Output);
        end

        function checks = noise_motion_checks(~,cfg,stats,dynamics)
        limit = cfg.validation.noiseProfile.maximumRmsNoiseToResponseSpanRatio*range(dynamics.Output);
        off = [stats.InputLevel]==0;
        checks = struct('MotorOffDriftClean',any(off) && all([stats(off).DriftSpan]<=limit));
        % A linear angle trend represents motion, but curvature must remain
        % visible. Compare the two halves' slopes over the whole window.
        deviation = zeros(numel(stats),1);
        for index = 1:numel(stats)
            output = stats(index).SteadyOutput;
            split = floor(numel(output)/2);
            time = (0:numel(output)-1)'/cfg.mcu.sampleRateHz;
            first = polyfit(time(1:split),output(1:split),1);
            last = polyfit(time(split+1:end),output(split+1:end),1);
            deviation(index) = abs(last(1)-first(1))*range(time);
        end
        checks.MotionRateStable = all(deviation<=limit);
        end

        function report_noise(~,~,result,~)
        disp(struct2table(result.Checks));
        fprintf('Position noise: motor-off and powered holds; linear travel is separated from residual noise, while off drift and changes of motion rate are gated.\n');
        stats = result.SegmentStats;
        disp(table([stats.InputLevel]',[stats.RmsNoise]',[stats.DriftSpan]', ...
            'VariableNames',{'Command','ResidualRmsRadians','ObservedTravelOrDriftRadians'}));
        figure('Name','Position off and powered noise','NumberTitle','off');
        plot(result.Spectrum.FrequencyHz,result.Spectrum.MeanPowerDensity);
        xlabel('Frequency (Hz)'); ylabel('Filtered angle residual PSD (rad^2/Hz)'); grid on;
        end

    end
end
