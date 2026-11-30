function result = run_plant_validation(cfg,outputIndices,workflow,acquireRun,readInteractive,options)
% Shared validation lifecycle; implementations retain their physical ordering.
arguments
    cfg struct
    outputIndices (1,:) double {mustBeInteger,mustBePositive}
    workflow
    acquireRun (1,1) function_handle
    readInteractive (1,1) function_handle
    options struct
end
validate_response_channels(cfg,outputIndices,options.ActuatorIndices);
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
result = struct('FirmwareIdentity',struct('Fingerprint',""), ...
    'Protocol',protocol,'InputNames',{config.SignalConfig.input_names(cfg)}, ...
    'OutputNames',{config.SignalConfig.output_names(cfg)},'ActuatorIndices',options.ActuatorIndices, ...
    'ValidatedOutputIndices',outputIndices,'Label',options.Label,'Passed',false,'Status',"Running", ...
    'RequiresFirmwareValidation',false,'Failure',struct('Identifier',"",'Message',"",'Stage',""), ...
    'OutputSanity',[],'SystemDynamics',[],'SampleRateAudit',[],'NoiseProfile',[], ...
    'FilterDesign',[],'Repeatability',[],'PoweredRepeatability',[],'OutputRange',[], ...
    'RepeatabilityFailures',struct('Stage',{},'Identifier',{},'Message',{},'QualificationRequired',{}), ...
    'Stages',struct('Name',{},'Status',{}), ...
    'RawRuns',struct('OutputSanity',{{}},'SystemDynamics',{{}},'NoiseProfile',{{}}, ...
        'FilterDesign',{{}},'Repeatability',{{}},'PoweredRepeatability',{{}},'OutputRange',{{}}));
io = struct('Config',cfg,'Options',options,'OutputIndices',outputIndices, ...
    'Acquire',@capture,'ReadInteractive',@read_interactive,'Observe',@observe, ...
    'ReplaceCapture',@replace_capture,'Save',@retain,'Stage',@set_stage);
workflowTimer = tic;
currentStage = "Characterization";
try
    names = ["Characterization","SampleRateAudit","NoiseProfile","Repeatability","OutputRange"];
    operations = {@workflow.characterize,@workflow.sampling,@workflow.noise,@workflow.repeatability,@workflow.coverage};
    for index = 1:numel(names)
        currentStage = names(index);
        result.Stages(end+1) = struct('Name',currentStage,'Status',"Running");
        retain(operations{index}(result,io));
        if result.RequiresFirmwareValidation
            result.Status = "RequiresFirmwareValidation";
            result.Stages(end).Status = result.Status;
            fprintf('Validation requires deploying the generated filter and a fresh hardware validation.\n');
            return
        end
        result.Stages(end).Status = "Passed";
    end
    result.Passed = true;
    result.Status = "Passed";
    fprintf('\nPlant validation completed in %.2f seconds.\n',toc(workflowTimer));
catch failure
    result.Failure = struct('Identifier',string(failure.identifier), ...
        'Message',string(failure.message),'Stage',currentStage);
    result.Status = "Failed";
    result.Stages(end).Status = "Failed";
    fprintf('\nPlant validation failed at %s in %.2f seconds.\n%s: %s\n', ...
        currentStage,toc(workflowTimer),failure.identifier,failure.message);
    if options.ThrowOnFailure, rethrow(failure); end
end

    function retain(fields)
        members = fieldnames(fields);
        for member = 1:numel(members)
            result.(members{member}) = fields.(members{member});
        end
    end
    function set_stage(name)
        currentStage = string(name);
    end
    function observe(raw)
        retain_identity(raw);
        result.RawRuns.(currentStage){end+1,1} = raw;
        workflow.validate_capture(raw,cfg,currentStage);
    end
    function replace_capture(raw)
        retain_identity(raw);
        result.RawRuns.(currentStage) = {raw};
        workflow.validate_capture(raw,cfg,currentStage);
    end
    function raw = capture(runCfg,runProtocol,commands,name)
        raw = acquireRun(runCfg,runProtocol,commands,name);
        retain_identity(raw);
        result.RawRuns.(currentStage){end+1,1} = raw;
        workflow.validate_capture(raw,runCfg,name);
    end
    function retain_identity(raw)
        identity = raw.FirmwareIdentity;
        assert(strlength(string(result.FirmwareIdentity.Fingerprint))==0 || ...
            string(identity.Fingerprint)==string(result.FirmwareIdentity.Fingerprint), ...
            'PlantValidation:FirmwareChanged','Acquisition firmware changed during validation. Restart validation with one verified build.');
        result.FirmwareIdentity = identity;
    end
    function raw = read_interactive(mcu,contract,initial,total,lead,provide,stop,recover,name,progress,optionName,closeOnStop)
        raw = readInteractive(mcu,contract,initial,total,lead,provide,stop,recover,name,progress,optionName,closeOnStop);
        observe(raw);
    end
end
function validate_response_channels(cfg, outputIndices, actuatorIndices)
if numel(outputIndices) ~= numel(actuatorIndices) || isempty(actuatorIndices) || ...
        any(actuatorIndices > numel(cfg.actuators)) || ...
        numel(unique(actuatorIndices)) ~= numel(actuatorIndices) || ...
        any(outputIndices > numel(cfg.outputs)) || numel(unique(outputIndices)) ~= numel(outputIndices) || ...
        any([cfg.outputs(outputIndices).signalRole]==config.OutputSignalRole.Diagnostic)
    error('PlantValidation:InvalidChannelPairs', ...
        'Choose one distinct filtered, non-diagnostic response output per selected actuator; indices must be distinct and in range.');
end
end
