classdef IdentificationDataset
    methods (Static)
        function data = normalize(data,inputOffset,outputOffset,transformOutput)
        data.InputData=map_samples(data.InputData,@(u) double(u)-inputOffset);
        data.OutputData=map_samples(data.OutputData,@(y) transformOutput(y)-outputOffset);
        end

        function result = append_training(result,extra,time,commands,name)
        training=result.DataSets(1).IdData;
        extra.InputName=training.InputName; extra.OutputName=training.OutputName;
        extra.InputUnit=training.InputUnit; extra.OutputUnit=training.OutputUnit;
        extra.TimeUnit=training.TimeUnit; extra.ExperimentName={name};
        result.DataSets(1).IdData=merge(training,extra);
        result.DataSets(1).TimeSeconds{end+1}=time;
        result.Profile.DataSets(1).InputCommands{end+1}=commands;
        end

        function data = trim_preparation(data,first)
        inputs=map_samples(data.InputData,@(u) u(first:end,:));
        outputs=map_samples(data.OutputData,@(y) y(first:end,:));
        trimmed=iddata(outputs,inputs,data.Ts);
        trimmed.ExperimentName=data.ExperimentName;
        trimmed.InputName=data.InputName; trimmed.OutputName=data.OutputName;
        trimmed.InputUnit=data.InputUnit; trimmed.OutputUnit=data.OutputUnit;
        trimmed.TimeUnit=data.TimeUnit;
        data=trimmed;
        end

        function bounds = output_range(data)
        output=data.OutputData;
        if iscell(output), output=vertcat(output{:}); end
        bounds=[min(output,[],1);max(output,[],1)].';
        end
    end
end

function result = map_samples(samples,transform)
if iscell(samples)
    result=cellfun(transform,samples,'UniformOutput',false);
else
    result=transform(samples);
end
end
