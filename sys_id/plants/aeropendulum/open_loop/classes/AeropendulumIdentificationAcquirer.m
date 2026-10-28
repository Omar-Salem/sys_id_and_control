classdef AeropendulumIdentificationAcquirer
    properties (Access = private)
        Config
        Protocol
        EquilibriumEvidence
        SystemDynamics
        AcquireRun
    end

    methods
        function obj = AeropendulumIdentificationAcquirer(cfg, protocol, equilibriumEvidence, systemDynamics, acquireRun)
        arguments
            cfg struct
            protocol struct
            equilibriumEvidence struct
            systemDynamics struct
            acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
        end
        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.EquilibriumEvidence = equilibriumEvidence;
        obj.SystemDynamics = systemDynamics;
        obj.AcquireRun = acquireRun;
        end

        function identification = run(obj, outputPath)
        cfg = obj.Config;
        evidence = obj.EquilibriumEvidence;
        map = evidence.Result;
        policy = AeropendulumIdentificationPolicy(map,cfg.safeStep.maximumExcursionFromHangingDegrees);
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        validateattributes(limits, {'numeric'}, {'size', [1 2]});
        baselineCommand = double(limits(1));
        maximumCommand = double(limits(2));
        validateattributes(maximumCommand, {'numeric'}, {'scalar', 'finite', '>', baselineCommand});
        baselineAngle = double(map.BaselinePitchRadians);
        validateattributes(baselineAngle, {'numeric'}, {'scalar', 'finite'});
        captures = cell(0, 1);
        save(outputPath, 'cfg', 'captures', 'baselineAngle', '-append');
        sharedAcquirer = IdentificationDataAcquirer( ...
            policy, cfg, obj.Protocol, ...
            obj.SystemDynamics, @capture_run);
        identification = sharedAcquirer.run();
        dynamicExperimentCount = numel(identification.Training.ExperimentName);
        ramp = AeropendulumIdentificationAcquirer.calibration_training_run(evidence.rawRun,evidence.plan);
        fprintf('Calibration training excludes %d trailing motor-off samples.\n',numel(evidence.rawRun.t)-numel(ramp.t));
        acquisition.RunValidator.validate_finite_vector( ...
            signals.RunData.primary_output(ramp),'y','equilibrium-map training');
        rampData = iddata(double(signals.RunData.primary_output(ramp)),double(ramp.u),1/cfg.mcu.sampleRateHz);
        trainingData = identification.DataSets(1).IdData;
        rampData.InputName = trainingData.InputName;rampData.OutputName = trainingData.OutputName;
        rampData.InputUnit = trainingData.InputUnit;rampData.OutputUnit = trainingData.OutputUnit;
        rampData.TimeUnit = trainingData.TimeUnit;rampData.ExperimentName = {'equilibrium_map_training'};
        identification.DataSets(1).IdData = merge(trainingData,rampData);
        identification.DataSets(1).TimeSeconds{end+1} = signals.RunData.elapsed_time_seconds(ramp.t);
        identification.Profile.DataSets(1).InputCommands{end+1} = ramp.u;
        fprintf('Added equilibrium ramp as one training experiment (%.1f s); validation and test exclude it.\n',numel(ramp.t)/cfg.mcu.sampleRateHz);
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
        identification.ExcitationTraining = getexp(identification.Training,1:dynamicExperimentCount);
        identification.Validation = identification.DataSets(2).IdData;
        identification.Extrapolation = identification.DataSets(3).IdData;
        identification.Test = identification.Extrapolation;
        identification.CommandLimits = [baselineCommand maximumCommand];
        identification.RawRuns = captures;
        identification.EquilibriumMap = map;
        identification.CalibrationRawRun = evidence.rawRun;
        identification.TrainingIncludesEquilibriumMap = true;
        identification.Coordinates = struct('InputOffsetUs', baselineCommand, ...
            'OutputOffsetRadians', baselineAngle, ...
            'Description', "Model data is command above motor-off and filtered angle from hanging; RawRuns retains original coordinates.");
        trainingAngles = vertcat(identification.Training.OutputData{:});
        excitationAngles = vertcat(identification.ExcitationTraining.OutputData{:});
        validationAngles = vertcat(identification.Validation.OutputData{:});
        testAngles = vertcat(identification.Test.OutputData{:});
        identification.Coverage = struct( ...
            'TrainingAngleRangeRadians', [min(trainingAngles), max(trainingAngles)], ...
            'ExcitationTrainingAngleRangeRadians', [min(excitationAngles), max(excitationAngles)], ...
            'ValidationAngleRangeRadians', [min(validationAngles), max(validationAngles)], ...
            'TestAngleRangeRadians', [min(testAngles), max(testAngles)]);
        save(outputPath, 'identification', '-append');

            function rawRun = capture_run(runCfg, protocol, commands, runName)
                rawRun = obj.AcquireRun(runCfg, protocol, commands, runName);
                captures{end+1, 1} = rawRun;
                save(outputPath, 'captures', '-append');
                pitch = unwrap(double(signals.RunData.primary_output(rawRun)));
                validateattributes(pitch,{'numeric'},{'vector','finite'});
            end
        end
    end
    methods (Static)
        function ramp = calibration_training_run(raw,plan)
        lastPowered=find(double(raw.u(:,1))~=double(plan.LevelsUs(1)),1,'last');
        assert(~isempty(lastPowered),'Identification:EmptyCalibration','Calibration contains no powered samples.');
        last=min(numel(raw.t),lastPowered+plan.SamplesPerLevel);
        ramp=struct('t',raw.t(1:last),'u',raw.u(1:last,:), 'y',raw.y(1:last,:));
        end

        function result = richness_data(identification)
        % Assess excitation only; preserve preparation for model initial history.
        result=identification;
        first=identification.Profile.MotorOffBaselineSampleCount+ ...
            identification.Profile.PoweredPreparationSampleCount+1;
        names={'Training','Validation','Extrapolation'};
        sources={identification.ExcitationTraining,identification.Validation,identification.Extrapolation};
        for k=1:numel(names)
            data=sources{k};
            inputs=cellfun(@(u) u(first:end,:),data.InputData,'UniformOutput',false);
            outputs=cellfun(@(y) y(first:end,:),data.OutputData,'UniformOutput',false);
            trimmed=iddata(outputs,inputs,data.Ts);
            trimmed.ExperimentName=data.ExperimentName;
            result.(names{k})=trimmed;
        end
        end
    end
end
