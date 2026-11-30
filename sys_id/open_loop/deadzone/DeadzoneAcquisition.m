classdef DeadzoneAcquisition
    properties (Access = private)
        Config
        Policy
        Protocol
        AcquireRun
    end

    methods
        function obj = DeadzoneAcquisition(policy, cfg, protocol, acquireRun)
        arguments
            policy
            cfg
            protocol
            acquireRun (1,1) function_handle
        end

        obj.Policy = policy;
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.AcquireRun = acquireRun;
        end

        function summary = run_sequence(obj, sequencePlan)
        inputSequence = sequencePlan.InputSequence(:);
        scalarInput = repelem(inputSequence, sequencePlan.SamplesPerLevel);
        appliedInput = signals.ActuatorInput.cast_actuator_input_values( ...
            obj.Config.actuators, scalarInput);
        rawRun = obj.AcquireRun( ...
            obj.Config, ...
            obj.Protocol, ...
            appliedInput, ...
            sequencePlan.RunName);
        acquisition.RunValidator.validate_finite_vector( ...
            signals.RunData.operational_outputs(rawRun, obj.Config), "y", sequencePlan.RunName);

        output = zeros(numel(inputSequence), 1);
        samples = cell(numel(inputSequence), 1);
        y = obj.Policy.motion_output(rawRun,sequencePlan.MeasureSampleCount);

        for levelIndex = 1:numel(inputSequence)
            levelEnd = levelIndex * sequencePlan.SamplesPerLevel;
            measureStart = levelEnd - sequencePlan.MeasureSampleCount + 1;
            levelSamples = y(measureStart:levelEnd);
            samples{levelIndex} = levelSamples(:);
            output(levelIndex) = median(levelSamples);
        end

        summary = struct();
        summary.StageName = sequencePlan.StageName;
        summary.RunName = sequencePlan.RunName;
        summary.Input = inputSequence;
        summary.Output = output;
        summary.Samples = samples;
        summary.RawRun = rawRun;
        summary.UpCount = sequencePlan.UpCount;
        summary.DownCount = sequencePlan.DownCount;
        end
    end
end
