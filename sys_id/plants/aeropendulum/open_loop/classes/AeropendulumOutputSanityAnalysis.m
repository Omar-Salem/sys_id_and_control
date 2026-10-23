classdef AeropendulumOutputSanityAnalysis
    properties (Access = private)
        Config
        Protocol
        ThrustMap
        AcquireRun
    end

    methods
        function obj = AeropendulumOutputSanityAnalysis(cfg, protocol, thrustMap, acquireRun)
        arguments
            cfg struct
            protocol struct
            thrustMap struct
            acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
        end
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.ThrustMap = thrustMap;
        obj.AcquireRun = acquireRun;
        end

        function result = run(obj)
            acquirer = AeropendulumStaircaseAcquisition( ...
                obj.Config, obj.Protocol, obj.ThrustMap, obj.AcquireRun);
            result = acquirer.run();
            result.Checks = struct( ...
                'ResponseObserved', max(result.ExcursionsRadians) >= result.MovementThresholdRadians, ...
                'CorrectDirection', min(result.ExcursionsRadians) >= -result.MovementThresholdRadians);
            result.Passed = all(structfun(@(passed) passed, result.Checks));
            result.RawRuns = {result.RawRun};
            if ~result.Passed
                disp(result.Checks);
                error('AeropendulumSanity:ChecksFailed', ...
                    'Output sanity failed. Check the baseline-relative response and direction.');
            end
        end
    end
end
