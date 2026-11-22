function tests=test_local_dynamics
tests=functiontests(localfunctions);
end

function testPlanUsesOnlyMeasuredNeighborsAtThreeInteriorPoints(testCase)
[cfg,map,dynamics]=fixture();
plan=AeropendulumLocalDynamics.plan(cfg,map,dynamics);
verifyEqual(testCase,plan.Trials.BaselineCommandUs,[1110;1110;1120;1120;1130;1130]);
verifyEqual(testCase,plan.Trials.StepCommandUs,[1115;1105;1125;1115;1135;1125]);
verifyEqual(testCase,plan.Trials.Direction,repmat(["Up";"Down"],3,1));
map.Holds=map.Holds(1:4,:);
verifyError(testCase,@() AeropendulumLocalDynamics.plan(cfg,map,dynamics),'LocalDynamics:InsufficientCoverage');
end

function testPairedRunsExcludeStartupAndRediscoverDirection(testCase)
for direction=[-1 1]
    [result,saved,reads]=run_fixture(testCase,"normal",direction);
    verifyTrue(testCase,result.Passed);
    verifyEqual(testCase,reads,6);
    verifyEqual(testCase,result.Summary.OutputDirection,repmat(direction,6,1));
    verifyEqual(testCase,result.Summary.Gain,repmat(direction*.003,6,1));
    verifyEqual(testCase,result.Summary.ActuatorTimeConstant,repmat([.1;.15],3,1),'AbsTol',1e-12);
    verifyEqual(testCase,result.Envelope.MaximumSettlingTimeSeconds,1.5,'AbsTol',1e-12);
    verifyEqual(testCase,result.Envelope.MaximumTauSeconds,1.0,'AbsTol',1e-12);
    verifyEqual(testCase,saved.result,result);
    verifyTrue(testCase,isfile(result.ReportPath));
    for index=1:6
        dataset=result.Records{index}.Dataset;
        verifyEqual(testCase,unique(dataset.RawRun.u),sort([dataset.BaselineCommand;dataset.StepCommand]));
        verifyGreaterThan(testCase,min(dataset.RawRun.u),1000);
        step=find(dataset.RawRun.u~=dataset.BaselineCommand,1);
        verifyEqual(testCase,dataset.RawRun.t(step)*1e-6,dataset.InputTiming.StepStartTimeSeconds,'AbsTol',1e-12);
        before=signals.RunData.primary_output(dataset.RawRun);
        verifyEqual(testCase,before(1:step-1),repmat(1.6+direction*.003*(dataset.BaselineCommand-1000),step-1,1));
    end
end
end

function testFitFailureIsSavedAndDoesNotClaimCompleteEnvelope(testCase)
[result,saved,reads]=run_fixture(testCase,"fit failure",1);
verifyFalse(testCase,result.Passed);
verifyFalse(testCase,result.Envelope.Complete);
verifyEqual(testCase,reads,6);
verifyFalse(testCase,result.Summary.Passed(1));
verifyTrue(testCase,isnan(result.Summary.Gain(1)));
verifyNotEmpty(testCase,saved.records{1}.RawRun);
verifyEqual(testCase,saved.records{1}.Failure.Identifier,"AeropendulumDynamics:PoorFit");
end

function testProtectionFailureStopsAndPreservesEvidence(testCase)
[~,saved,reads,failure]=run_fixture(testCase,"protection",1);
verifyEqual(testCase,failure,'LocalDynamics:CaptureRejected');
verifyEqual(testCase,reads,1);
verifyTrue(testCase,saved.records{1}.Status.Rejected);
verifyNotEmpty(testCase,saved.records{1}.RawRun);
end

function testUnsettledBaselineStopsBeforeAnyPerturbation(testCase)
[~,saved,reads,failure]=run_fixture(testCase,"unsettled",1);
verifyEqual(testCase,failure,'LocalDynamics:CaptureRejected');
verifyEqual(testCase,reads,1);
verifyEqual(testCase,unique(saved.records{1}.RawRun.u),[1000;1110]);
verifyTrue(testCase,contains(saved.records{1}.Status.Reason,'failed to settle'));
end

function testTransportFailureStopsAndPreservesPartialCapture(testCase)
[~,saved,reads,failure]=run_fixture(testCase,"transport",1);
verifyEqual(testCase,failure,'Test:TransportFailure');
verifyEqual(testCase,reads,1);
verifyNotEmpty(testCase,saved.records{1}.RawRun);
verifyEqual(testCase,saved.records{1}.Failure.Identifier,"Test:TransportFailure");
end

function [result,saved,reads,failure]=run_fixture(testCase,mode,direction)
[cfg,map,dynamics]=fixture();protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
folder=tempname;mkdir(folder);testCase.addTeardown(@() rmdir(folder,'s'));
path=fullfile(folder,'local.mat');reads=0;analyzed=0;result=[];failure='';
guard=AeropendulumBaselineGuard(deg2rad(.5),60,@rest);
try
    result=AeropendulumLocalDynamics.run(cfg,protocol,map,dynamics,guard,path,@read,@analyze);
catch problem
    failure=problem.identifier;
    if mode=="normal" || mode=="fit failure",rethrow(problem);end
end
saved=load(path);
    function raw=rest(~,~,commands,~)
        raw=struct('t',(0:numel(commands)-1)'/cfg.mcu.sampleRateHz*1e6,'u',commands, ...
            'y',[repmat(1.6,numel(commands),1),nan(numel(commands),1)]);
    end
    function raw=read(~,~,initial,count,~,command,observe,~,~,~,optionName,closeOnStop)
        assert(optionName=="CloseOnStop" && closeOnStop);
        reads=reads+1;
        raw=struct('t',zeros(0,1),'u',zeros(0,1),'y',zeros(0,2),'requestedInput',zeros(0,1));
        for index=1:count
            value=initial;
            if index>protocol.initialCommandPrimeCount,value=command(raw);end
            filtered=1.6+direction*.003*(value-1000);
            if mode=="protection" && value>1000,filtered=1.6+deg2rad(cfg.controller.maximumAngleDegrees+1);end
            if mode=="unsettled" && value>1000,filtered=filtered+.0001*(index-protocol.initialCommandPrimeCount);end
            raw.t(end+1,1)=(index-1)/cfg.mcu.sampleRateHz*1e6;
            raw.u(end+1,1)=value;raw.y(end+1,:)=[filtered NaN];raw.requestedInput(end+1,1)=value;
            if observe(raw),return;end
            if mode=="transport" && index==150,error('Test:TransportFailure','Synthetic transport failure');end
        end
        error('Test:CaptureDidNotComplete','Local acquisition did not complete');
    end
    function fit=analyze(dataset)
        analyzed=analyzed+1;
        if mode=="fit failure" && analyzed==1,error('AeropendulumDynamics:PoorFit','Synthetic fit rejection');end
        offset=(dataset.BaselineCommand-1100)*.02+.2*(dataset.CommandDelta<0);
        fit=struct('Gain',direction*.003,'ActuatorTimeConstant',.1+.05*(dataset.CommandDelta<0), ...
            'InputDelay',.1,'Tau',.2+offset, ...
            'SettlingTime',.7+offset,'BandwidthHz',1+offset,'BandwidthUpperConfidenceHz',1.2+offset);
    end
end

function [cfg,map,dynamics]=fixture()
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz=50;
command=(1105:5:1135)';angle=rad2deg(.003*(command-1000));
holds=table(repmat("Ascending",7,1),command,angle,true(7,1), ...
    'VariableNames',{'Direction','CommandUs','AngleFromHangingDegrees','Stable'});
map=struct('ReferenceStable',true,'Deadzone',struct('Confirmed',true,'BreakawayCommandUs',1105),'Holds',holds);
dynamics=struct('Tau',.2,'SettlingTime',.5,'BandwidthHz',1,'BandwidthUpperConfidenceHz',1.2);
end
