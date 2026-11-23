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
            data=IdentificationDataset.normalize(data,baselineCommand,baselineAngle,@(y) unwrap(double(y)));
            data.InputName = {'escPulseWidthAboveMotorOff'};
            data.OutputName = {'angleFromHanging'};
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
            'Description', "Model data is command above motor-off and filtered angle from hanging; RawRuns retains original coordinates.");
        identification.Coverage = struct( ...
            'TrainingAngleRangeRadians',IdentificationDataset.output_range(identification.Training), ...
            'ExcitationTrainingAngleRangeRadians',IdentificationDataset.output_range(identification.ExcitationTraining), ...
            'ValidationAngleRangeRadians',IdentificationDataset.output_range(identification.Validation), ...
            'TestAngleRangeRadians',IdentificationDataset.output_range(identification.Test));
        end

        function prepared=decimate(data,factor)
        validateattributes(factor,{'numeric'},{'scalar','integer','positive','finite'});
        output=cellfun(@(y)resample(y,1,factor),data.OutputData,'UniformOutput',false);
        input=cellfun(@(u)u(1:factor:end,:),data.InputData,'UniformOutput',false);
        first=getexp(data,1);
        prepared=iddata(output,input,first.Ts*factor);
        prepared.InputName=data.InputName;prepared.OutputName=data.OutputName;
        prepared.InputUnit=data.InputUnit;prepared.OutputUnit=data.OutputUnit;
        prepared.ExperimentName=data.ExperimentName;prepared.TimeUnit=data.TimeUnit;
        end

        function [prediction,fitPercent]=replay_original_rate(model,original,prepared)
        output=cell(size(original.OutputData));fitPercent=zeros(1,numel(output));
        for experiment=1:numel(output)
            measured=getexp(original,experiment);fitting=getexp(prepared,experiment);
            simulated=compare(fitting,model,Inf,compareOptions('InitialCondition','z'));
            time=(0:size(measured.OutputData,1)-1).'*measured.Ts;
            modelTime=(0:size(simulated.OutputData,1)-1).'*simulated.Ts;
            % Extend only the final partial output interval, never the command map.
            output{experiment}=interp1(modelTime,simulated.OutputData,time,'linear','extrap');
            fitPercent(experiment)=100*(1-norm(measured.OutputData-output{experiment})/ ...
                norm(measured.OutputData-mean(measured.OutputData)));
        end
        first=getexp(original,1);
        prediction=iddata(output,original.InputData,first.Ts);
        prediction.InputName=original.InputName;prediction.OutputName=original.OutputName;
        prediction.InputUnit=original.InputUnit;prediction.OutputUnit=original.OutputUnit;
        prediction.TimeUnit=original.TimeUnit;
        prediction.ExperimentName=original.ExperimentName;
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
