classdef AeropendulumIdentificationDataset
    % Prepare acquired experiments; hardware acquisition belongs to the shared acquirer.
    methods (Static)
        function identification = prepare(cfg,evidence,identification,captures)
        map=evidence.Result;
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        validateattributes(limits, {'numeric'}, {'size', [1 2]});
        baselineCommand = double(limits(1));
        maximumCommand = double(limits(2));
        validateattributes(maximumCommand, {'numeric'}, {'scalar', 'finite', '>', baselineCommand});
        baselineAngle = double(map.BaselinePitchRadians);
        validateattributes(baselineAngle, {'numeric'}, {'scalar', 'finite'});
        for index = 1:numel(identification.DataSets)
            data = identification.DataSets(index).IdData;
            assert(numel(data.InputName)==2 && numel(data.OutputName)==2, ...
                'Aeropendulum:IdentificationChannelContract', ...
                'Acquire command/voltage inputs and filtered angle/current outputs through the shared workflow.');
            data.InputData=cellfun(@(u)[double(u(:,1))-baselineCommand,double(u(:,2))], ...
                data.InputData,'UniformOutput',false);
            data.OutputData=cellfun(@(y)[unwrap(double(y(:,1)))-baselineAngle,double(y(:,2))], ...
                data.OutputData,'UniformOutput',false);
            data.InputName = {'escPulseWidthAboveMotorOff','busVoltageVolts'};
            data.OutputName = {'angleFromHanging','currentMilliamps'};
            identification.DataSets(index).IdData = data;
            identification.DataSets(index).InputSamples = data.InputData;
            identification.DataSets(index).OutputSamples = data.OutputData;
        end
        identification.Training = identification.DataSets(1).IdData;
        identification.ExcitationTraining = identification.Training;
        identification.Validation = identification.DataSets(2).IdData;
        identification.Extrapolation = identification.DataSets(3).IdData;
        identification.Test = identification.Extrapolation;
        identification.CommandLimits = [baselineCommand maximumCommand];
        identification.RawRuns = captures;
        identification.EquilibriumMap = map;
        identification.Coordinates = struct('InputOffsetUs', baselineCommand, ...
            'OutputOffsetRadians', baselineAngle, ...
            'Description', "Inputs are command above motor-off and measured bus voltage; outputs are filtered angle from hanging and current. RawRuns retains original coordinates.");
        identification.Coverage = struct( ...
            'TrainingAngleRangeRadians',IdentificationDataset.output_range(identification.Training(:,1,:)), ...
            'ExcitationTrainingAngleRangeRadians',IdentificationDataset.output_range(identification.ExcitationTraining(:,1,:)), ...
            'ValidationAngleRangeRadians',IdentificationDataset.output_range(identification.Validation(:,1,:)), ...
            'TestAngleRangeRadians',IdentificationDataset.output_range(identification.Test(:,1,:)));
        end

        function record_capture(path,rawRun)
        saved=load(path,'captures');
        captures=saved.captures;
        captures{end+1,1}=rawRun;
        save(path,'captures','-append');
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
            trimmed=IdentificationDataset.trim_preparation(data,first);
            result.(names{k})=trimmed;
        end
        end
    end
end
