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
        dynamicExperimentCount = numel(identification.Training.ExperimentName);
        ramp = AeropendulumIdentificationDataset.calibration_training_run(evidence.rawRun,evidence.plan);
        fprintf('Calibration training excludes %d trailing motor-off samples.\n',numel(evidence.rawRun.t)-numel(ramp.t));
        acquisition.RunValidator.validate_finite_vector( ...
            signals.RunData.primary_output(ramp),'y','equilibrium-map training');
        rampData = iddata(double(signals.RunData.primary_output(ramp)),double(ramp.u),1/cfg.mcu.sampleRateHz);
        identification=IdentificationDataset.append_training(identification,rampData, ...
            signals.RunData.elapsed_time_seconds(ramp.t),ramp.u,'equilibrium_map_training');
        fprintf('Added equilibrium ramp as one training experiment (%.1f s); validation and test exclude it.\n',numel(ramp.t)/cfg.mcu.sampleRateHz);
        for index = 1:numel(identification.DataSets)
            data = identification.DataSets(index).IdData;
            data=IdentificationDataset.normalize(data,baselineCommand,baselineAngle,@(y) unwrap(double(y)));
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
        identification.Coverage = struct( ...
            'TrainingAngleRangeRadians',IdentificationDataset.output_range(identification.Training), ...
            'ExcitationTrainingAngleRangeRadians',IdentificationDataset.output_range(identification.ExcitationTraining), ...
            'ValidationAngleRangeRadians',IdentificationDataset.output_range(identification.Validation), ...
            'TestAngleRangeRadians',IdentificationDataset.output_range(identification.Test));
        end

        function record_capture(path,rawRun)
        saved=load(path,'captures');
        captures=saved.captures;
        captures{end+1,1}=rawRun;
        save(path,'captures','-append');
        end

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
            trimmed=IdentificationDataset.trim_preparation(data,first);
            result.(names{k})=trimmed;
        end
        end
    end
end
