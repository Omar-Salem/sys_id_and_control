classdef AeropendulumOutputSanityAnalysis
    properties (Access = private)
        Config
        Protocol
        ThrustMap
        StreamRun
    end

    methods
        function obj = AeropendulumOutputSanityAnalysis(cfg, protocol, thrustMap, streamRun)
        arguments
            cfg struct
            protocol struct
            thrustMap struct
            streamRun (1, 1) function_handle = @acquisition.Firmware.read_interactive_hardware_run
        end
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.ThrustMap = thrustMap;
        obj.StreamRun = streamRun;
        end

        function result = run(obj)
            acquisition = AeropendulumStaircaseAcquisition( ...
                obj.Config, obj.Protocol, obj.ThrustMap, obj.StreamRun);
            result = acquisition.run("Sanity");
            result.Passed = result.StopReason == "TargetReached";
            result.TargetAnglesRadians = pi/4;
            result.TargetCommandsUs = NaN;
            result.TargetExcursionsRadians = NaN;
            result.RawRuns = {result.RawRun};
            if ~result.Passed
                error('AeropendulumSanity:TargetNotReached', ...
                    'Continuous staircase stopped at %s before reaching pi/4 rad within the physics ceiling.', ...
                    result.StopReason);
            end
            result.TargetCommandsUs = result.CommandsUs(end);
            result.TargetExcursionsRadians = result.ExcursionsRadians(end);
        end
    end
end
