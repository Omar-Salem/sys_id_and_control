classdef AeropendulumIdentificationAcquirer
    properties (Access = private)
        Config
        Protocol
        Selection
        SystemDynamics
        AcquireRun
    end

    methods
        function obj = AeropendulumIdentificationAcquirer(cfg, protocol, selection, systemDynamics, acquireRun)
        arguments
            cfg struct
            protocol struct
            selection struct
            systemDynamics struct
            acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
        end
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.Selection = selection;
        obj.SystemDynamics = systemDynamics;
        obj.AcquireRun = acquireRun;
        end

        function identification = run(obj, outputPath)
        cfg = obj.Config;
        selection = obj.Selection;
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        validateattributes(limits, {'numeric'}, {'size', [1 2]});
        baselineCommand = double(limits(1));
        maximumCommand = min(double(selection.CommandUs), double(limits(2)));
        validateattributes(maximumCommand, {'numeric'}, {'scalar', 'finite', '>', baselineCommand});
        baselineAngle = double(obj.SystemDynamics.YInitial);
        validateattributes(baselineAngle, {'numeric'}, {'scalar', 'finite'});
        % Both operating and extrapolation profiles must stay inside this bound.
        cfg.actuators.upperLimit = maximumCommand;
        captures = cell(0, 1);
        save(outputPath, 'cfg', 'selection', 'captures', 'baselineAngle', '-append');
        sharedAcquirer = IdentificationDataAcquirer( ...
            AeropendulumIdentificationPolicy(), cfg, obj.Protocol, ...
            obj.SystemDynamics, @capture_run);
        identification = sharedAcquirer.run();
        for index = 1:numel(identification.DataSets)
            data = identification.DataSets(index).IdData;
            data.InputData = cellfun(@(u) double(u)-baselineCommand, ...
                data.InputData, 'UniformOutput', false);
            data.OutputData = cellfun(@(y) unwrap(double(y))-baselineAngle, ...
                data.OutputData, 'UniformOutput', false);
            data.InputName = {'escPulseWidthAboveMotorOff'};
            data.OutputName = {'angleFromHanging'};
            identification.DataSets(index).IdData = data;
            identification.DataSets(index).InputSamples = data.InputData;
            identification.DataSets(index).OutputSamples = data.OutputData;
        end
        identification.Training = identification.DataSets(1).IdData;
        identification.Validation = identification.DataSets(2).IdData;
        identification.Extrapolation = identification.DataSets(3).IdData;
        identification.Test = identification.Extrapolation;
        identification.CommandLimits = [baselineCommand maximumCommand];
        identification.RawRuns = captures;
        identification.Coordinates = struct('InputOffsetUs', baselineCommand, ...
            'OutputOffsetRadians', baselineAngle, ...
            'Description', "Model data is command above motor-off and filtered angle from hanging; RawRuns retains original coordinates.");
        trainingAngles = vertcat(identification.Training.OutputData{:});
        validationAngles = vertcat(identification.Validation.OutputData{:});
        testAngles = vertcat(identification.Test.OutputData{:});
        identification.Coverage = struct( ...
            'TrainingAngleRangeRadians', [min(trainingAngles), max(trainingAngles)], ...
            'ValidationAngleRangeRadians', [min(validationAngles), max(validationAngles)], ...
            'TestAngleRangeRadians', [min(testAngles), max(testAngles)]);
        save(outputPath, 'identification', '-append');

            function rawRun = capture_run(runCfg, protocol, commands, runName)
                rawRun = obj.AcquireRun(runCfg, protocol, commands, runName);
                captures{end+1, 1} = rawRun;
                save(outputPath, 'captures', '-append');
                pitch = unwrap(double(signals.RunData.primary_output(rawRun)));
                if any(abs(pitch-baselineAngle) > deg2rad(selection.MaximumExcursionFromHangingDegrees))
                    error('AeropendulumIdentification:ExcursionExceeded', ...
                        'Filtered excursion exceeded the envelope. Capture saved; stopping.');
                end
            end
        end
    end
end
