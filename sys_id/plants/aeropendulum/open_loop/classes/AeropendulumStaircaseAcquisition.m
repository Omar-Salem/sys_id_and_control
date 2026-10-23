classdef AeropendulumStaircaseAcquisition
    properties (Access = private)
        Config
        Protocol
        ThrustMap
        StreamRun
    end
    methods
        function obj = AeropendulumStaircaseAcquisition(cfg, protocol, map, streamRun)
            arguments
                cfg struct
                protocol struct
                map struct
                streamRun (1, 1) function_handle = @acquisition.Firmware.read_interactive_hardware_run
            end
            obj.Config = cfg;
            obj.Protocol = protocol;
            obj.ThrustMap = map;
            obj.StreamRun = streamRun;
        end

        function result = run(obj, purpose, options)
            arguments
                obj
                purpose (1, 1) string
                options.StartCommandUs (1, 1) double = signals.ActuatorInput.lower_limit(obj.Config.actuators)
                options.OnProgress (1, 1) function_handle = @(~, ~) []
            end
            cfg = obj.Config;
            fs = cfg.mcu.sampleRateHz;
            controller = AeropendulumStaircaseController( ...
                cfg, obj.Protocol, obj.ThrustMap, purpose, options.StartCommandUs);
            baseline = signals.ActuatorInput.lower_limit(cfg.actuators);
            levelCount = ceil((signals.ActuatorInput.upper_limit(cfg.actuators) - baseline) / ...
                (.01 * (cfg.actuators.fullScaleUpperLimit - cfg.actuators.fullScaleLowerLimit)));
            prime = max(obj.Protocol.initialCommandPrimeCount, obj.Protocol.preResponseCommandSampleCount);
            duration = cfg.staircase.baselineSeconds + prime/fs + ...
                levelCount * cfg.staircase.maximumHoldSeconds + cfg.staircase.motorOffTailSeconds;
            recovery = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, ...
                repmat(baseline, max(1, ceil(cfg.staircase.motorOffTailSeconds * fs)), 1));
            revision = -1;
            rawRun = obj.StreamRun(cfg.mcu, obj.Protocol, baseline, ceil(duration * fs), ...
                max(1, round(cfg.staircase.commandLeadSeconds * fs)), ...
                @(~) controller.DesiredCommand, @observe, @(~) recovery, ...
                "aeropendulum continuous " + lower(purpose) + " staircase");
            acquisition.RunValidator.validate_acquisition(rawRun, ...
                rawRun.requestedInput(1:numel(rawRun.t), :), obj.Protocol, fs, "continuous staircase");
            acquisition.RunValidator.validate_output_sanity(rawRun, "continuous staircase", cfg.validation.outputSanity);
            result = controller.result();
            if ~controller.Stopped
                result.StopReason = "AcquisitionTimeout";
            end
            result.RawRun = rawRun;
            options.OnProgress(result, rawRun);

            function stop = observe(run)
                controller.observe(run);
                stop = controller.Stopped;
                if controller.Revision ~= revision && ~isempty(run.t)
                    revision = controller.Revision;
                    options.OnProgress(controller.result(), run);
                end
            end
        end
    end
end
