classdef AeropendulumDynamicNoiseAcquisition
    % Dedicated moving-operation trials owned by noise profiling.
    methods (Static)
        function result = run(cfg, protocol, dynamics, acquireRun)
        settings = cfg.validation.noiseProfile.dynamic;
        validateattributes(settings.runCount, {'numeric'}, {'scalar', 'integer', '>=', 3});
        validateattributes(settings.minimumCycles, {'numeric'}, {'scalar', 'finite', 'positive'});
        fs = cfg.mcu.sampleRateHz;
        frequencies = signals.TwoToneInput.frequencies(dynamics.BandwidthHz, fs);
        lowFrequency = frequencies(1);
        activeCount = ceil(settings.minimumCycles/lowFrequency*fs);
        time = (0:activeCount-1).'/fs;
        resetCommand = signals.ActuatorInput.lower_limit(cfg.actuators);
        active = signals.TwoToneInput.bounded(cfg, time, dynamics, fs, resetCommand, dynamics.StepCommand);
        resetCount = max(2, ceil(dynamics.SettlingTime*fs));
        reset = repmat(resetCommand, resetCount, 1);
        commands = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, [reset; active; reset]);
        indices = resetCount+(1:activeCount);
        runs = cell(settings.runCount, 1);
        responses = zeros(activeCount, settings.runCount);
        fprintf('\nDynamic noise profiling: %d independent bounded two-tone trials; %.2f s active, %.2f s reset before/after; %.0f to %.0f us.\n', ...
            settings.runCount, activeCount/fs, resetCount/fs, min(active), max(active));
        for index = 1:settings.runCount
            fprintf('  Dynamic noise trial %d/%d\n', index, settings.runCount);
            runs{index} = acquireRun(cfg, protocol, commands, ...
                sprintf('aeropendulum dynamic noise trial %d/%d', index, settings.runCount));
            acquisition.RunValidator.validate_finite_vector( ...
                signals.RunData.operational_outputs(runs{index}, cfg), 'y', 'dynamic noise trial');
            output = signals.RunData.primary_output(runs{index});
            responses(:, index) = output(indices);
        end
        result = struct('RawRuns', {runs}, 'OutputMatrix', responses, ...
            'ActiveIndices', indices, 'SampleRateHz', fs, 'AppliedInput', commands, ...
            'TimeSeconds', time, 'Metrics', measurement_filtering.OperationalNoiseAnalysis.measure(responses));
        fprintf('Dynamic noise: P95 response variation %.2f%% of span (limit %.2f%%).\n', ...
            100*result.Metrics.NoiseRatio, 100*settings.maximumNoiseToResponseSpanRatio);
        end
    end
end
