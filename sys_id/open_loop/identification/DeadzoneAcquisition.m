classdef DeadzoneAcquisition
    properties (Access = private)
        Config
        Protocol
        RunAcquirer
    end

    methods
        function obj = DeadzoneAcquisition(cfg, protocol, runAcquirer)
        arguments
            cfg
            protocol
            runAcquirer = OpenLoopRunAcquirer()
        end

        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.RunAcquirer = runAcquirer;
        end

        function summary = run_sequence(obj, sequencePlan)
        inputSequence = sequencePlan.InputSequence(:);
        scalarInput = repelem(inputSequence, sequencePlan.SamplesPerLevel);
        rawRun = obj.RunAcquirer.acquire_raw_run( ...
            obj.Config, ...
            obj.Protocol, ...
            scalarInput, ...
            sequencePlan.RunName);

        output = zeros(numel(inputSequence), 1);
        samples = cell(numel(inputSequence), 1);
        y = core.RunData.primary_output(rawRun);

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
