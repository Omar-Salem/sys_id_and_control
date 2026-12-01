function result = run_identification(cfg,protocol,workflow,evidencePath,acquireRun,readInteractive)
% Fixed identification lifecycle; implementations supply experiments and models.
arguments
    cfg struct
    protocol struct
    workflow
    evidencePath (1,1) string
    acquireRun (1,1) function_handle
    readInteractive (1,1) function_handle
end
workflowTimer = tic;
dataRoot = fileparts(evidencePath);
validationPath = fullfile(dataRoot,string(cfg.mcu.plantIdentity)+"_validation.mat");
validationEvidence = require_plant_validation(cfg,validationPath,workflow.ValidationResultVariable, ...
    @(current,saved) workflow.validation_repeatability_policy(current,saved));
if ~isfolder(dataRoot), mkdir(dataRoot); end
result = struct('FirmwareIdentity',validationEvidence.FirmwareIdentity,'cfg',cfg,'protocol',protocol,'validationEvidence',validationEvidence, ...
    'Passed',false,'IdentificationPassed',false,'ControllerIsDeploymentReady',false, ...
    'Status',"Running",'ControlStatus',"NotRun", ...
    'validationSavedAt',datetime('now','TimeZone','UTC'), ...
    'Failure',struct('Stage',"",'Identifier',"",'Message',""), ...
    'Stages',struct('Name',{},'Status',{}),'RawRuns',struct());
save(evidencePath,'-struct','result');
io = struct('Acquire',@capture,'ReadInteractive',@read_interactive,'Save',@retain, ...
    'DataRoot',dataRoot,'EvidencePath',evidencePath);
stage = "Characterization";
try
    % This sequence is shared and fixed, not supplied as an arbitrary stage list.
    names = ["Characterization","Identification","Richness","ModelFitting"];
    operations = {@workflow.characterize,@workflow.acquire,@workflow.richness,@workflow.fit};
    for index = 1:numel(names)
        stage = names(index);
        result.RawRuns.(stage) = cell(0,1);
        result.Stages(end+1) = struct('Name',stage,'Status',"Running");
        persist_status();
        retain(operations{index}(result,io));
        result.Stages(end).Status = "Passed";
        persist_status();
    end
    result.IdentificationPassed = true;
    stage = "Control";
    result.Stages(end+1) = struct('Name',stage,'Status',"Running");
    result.ControlStatus = "Running";
    result.RawRuns.Control = cell(0,1);
    persist_status();
    if workflow.ControlImplemented
        retain(workflow.control(result,io));
        assert(result.ControllerIsDeploymentReady,'Identification:ControlNotReady', ...
            'Control implementation did not establish deployment readiness.');
        result.ControlStatus = "Passed";
        result.Stages(end).Status = "Passed";
        result.Passed = result.ControllerIsDeploymentReady;
        result.Status = "DeploymentReady";
    else
        result.ControlStatus = "NotImplemented";
        result.Stages(end).Status = "NotImplemented";
        result.Status = "IdentificationComplete";
        fprintf('Identification passed. Control is not implemented for %s; this result is not deployment ready.\n',cfg.mcu.plantIdentity);
    end
    result.validationSavedAt = datetime('now','TimeZone','UTC');
    persist_status();
    fprintf('Identification workflow %s: %s in %.2f seconds. Evidence: %s\n', ...
        cfg.mcu.plantIdentity,result.Status,toc(workflowTimer),evidencePath);
catch failure
    result.Failure = struct('Stage',stage,'Identifier',string(failure.identifier), ...
        'Message',string(failure.message));
    result.Status = "Failed";
    if stage == "Control", result.ControlStatus = "Failed"; end
    result.Stages(end).Status = "Failed";
    result.validationSavedAt = datetime('now','TimeZone','UTC');
    persist_status();
    fprintf('Identification workflow failed at %s in %.2f seconds. Evidence retained: %s\n', ...
        stage,toc(workflowTimer),evidencePath);
    rethrow(failure);
end

    function retain(fields)
        members = fieldnames(fields);
        for member = 1:numel(members)
            result.(members{member}) = fields.(members{member});
        end
        if ~isempty(members)
            save(evidencePath,'-struct','fields','-append');
        end
    end

    function persist_status()
        status = struct('Passed',result.Passed,'IdentificationPassed',result.IdentificationPassed, ...
            'ControllerIsDeploymentReady',result.ControllerIsDeploymentReady, ...
            'Status',result.Status,'ControlStatus',result.ControlStatus, ...
            'Failure',result.Failure,'Stages',result.Stages,'RawRuns',result.RawRuns, ...
            'validationSavedAt',result.validationSavedAt);
        save(evidencePath,'-struct','status','-append');
    end

    function raw = capture(runCfg,runProtocol,commands,name)
        raw = acquireRun(runCfg,runProtocol,commands,name);
        retain_capture(raw);
    end

    function raw = read_interactive(mcu,contract,initial,total,lead,provide,stop,recover,name,progress,optionName,closeOnStop)
        raw = readInteractive( ...
            mcu,contract,initial,total,lead,provide,stop,recover,name,progress,optionName,closeOnStop);
        retain_capture(raw);
    end

    function retain_capture(raw)
        assert(string(raw.FirmwareIdentity.Fingerprint)==string(result.FirmwareIdentity.Fingerprint), ...
            'Identification:FirmwareChanged', ...
            'Acquisition firmware differs from the validated build. Rerun validation with the running firmware.');
        result.RawRuns.(stage){end+1,1} = raw;
        captures = struct('RawRuns',result.RawRuns);
        save(evidencePath,'-struct','captures','-append');
    end
end
