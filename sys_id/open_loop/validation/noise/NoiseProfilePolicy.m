classdef NoiseProfilePolicy
    properties (Constant)
        MinimumWindowSamples = 8
        MinimumWindowCycles = 3
    end
    methods (Static)
        function count = window_sample_count(sampleRateHz, bandHz)
        count = max(NoiseProfilePolicy.MinimumWindowSamples, ...
            ceil(NoiseProfilePolicy.MinimumWindowCycles * sampleRateHz / bandHz));
        end
    end
    methods
        function references = noise_references(~, dynamics)
        references = struct('RecoverySeconds',dynamics.SettlingTime, ...
            'FrequencyUpperHz',max(dynamics.BandwidthHz,dynamics.BandwidthUpperConfidenceHz));
        end

        function span = noise_response_span(~, stats, ~)
        span = range([stats.SteadyMedian]);
        end

        function checks = noise_motion_checks(~, ~, ~, ~)
        checks = struct();
        end

        function report_noise(~,cfg,result,dynamics)
        labels = compose("Command %.4g %s",result.Spectrum.InputLevels,string(cfg.actuators.units));
        reporting.NoiseProfileReport.plot_dynamics_band(result.Spectrum,labels, ...
            vertcat(result.SegmentStats.Residual),dynamics,result,string(cfg.outputs.units));
        end

        function inputLevels = build_input_levels(~,cfg)
        inputLimits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
        inputSpan=signals.ActuatorInput.calculate_actuator_input_span(cfg.actuators);
        inputFractions=[0,0.30,0.60,0.90];
        baselineCommand=max(inputLimits(1),min(0,inputLimits(2)));
        inputLevels=unique(signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators,[inputLimits(1)+inputFractions*inputSpan,baselineCommand]),'stable');
        inputLevels=inputLevels(:);
        end
    end
end
