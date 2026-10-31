function tests = test_live_equilibrium_acquisition
tests=functiontests(localfunctions);
end

function testAscentUsesConfiguredCommandIncrement(testCase)
[cfg,protocol,dynamics,plan]=fixture();
read=@(varargin) simulate("normal",varargin{:});
[~,actual,~]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);
up=actual.LevelsUs(actual.Directions=="Ascending");
step=AeropendulumEquilibriumMap.settings().commandStepUs;
verifyEqual(testCase,up(up>=1145),(1145:step:1150)');
verifyEqual(testCase,diff(up(up<=1145)),repmat(5,nnz(up<=1145)-1,1));
end

function testTransientCrossingWaitsForSettledMean(testCase)
[cfg,protocol,dynamics,plan]=fixture();
read=@(varargin) simulate("settling",varargin{:});
[~,actual,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);
verifyFalse(testCase,status.AngleLimitReached);
index=find(actual.LevelsUs==1120 & actual.Directions=="Ascending",1);
verifyGreaterThan(testCase,actual.HoldEnds(index)-actual.HoldStarts(index)+1,plan.SamplesPerLevel);
verifyEqual(testCase,max(actual.LevelsUs),1150);
end

function testInitialDiscoverySkipsQuietCommandsWithoutDynamics(testCase)
[cfg,protocol,~,~]=fixture();
plan=AeropendulumEquilibriumAcquisition.plan(cfg,[]);
read=@(varargin) simulate("normal",varargin{:});
[~,actual,~]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,[],read);
quiet=actual.Directions=="Ascending" & actual.LevelsUs<=1100;
verifyTrue(testCase,any(quiet));
verifyLessThan(testCase,max(actual.HoldEnds(quiet)-actual.HoldStarts(quiet)+1),plan.SamplesPerLevel);
moving=find(actual.Directions=="Ascending" & actual.LevelsUs==1105,1);
verifyGreaterThanOrEqual(testCase,actual.HoldEnds(moving)-actual.HoldStarts(moving)+1,plan.SamplesPerLevel);
end

function testReachesConfiguredExcursionThenStaircasesDown(testCase)
[cfg,protocol,dynamics,plan]=fixture();
read=@(varargin) simulate("normal",varargin{:});
[raw,actual,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);
verifyFalse(testCase,status.AngleLimitReached);
verifyEqual(testCase,max(double(raw.u)),1150);
verifyGreaterThanOrEqual(testCase,max(rad2deg(1.6-raw.y(:,1))),50-1e-10);
verifyTrue(testCase,any(actual.Directions=="Descending"));
down=actual.LevelsUs(actual.Directions=="Descending");
verifyGreaterThanOrEqual(testCase,min(down),1100);
lastPowered=find(raw.u~=1000,1,'last');
verifyEqual(testCase,raw.u(lastPowered),1100);
verifyEqual(testCase,raw.u(lastPowered+1),1000);
verifyEqual(testCase,raw.u(end),1000);
verifyLessThan(testCase,numel(raw.t),numel(plan.Commands));
verifyTrue(testCase,contains(status.Reason,'reached hanging rest'));
result=AeropendulumEquilibriumMap.analyze(cfg,actual,raw);
verifyTrue(testCase,result.Deadzone.Confirmed);
verifyEqual(testCase,result.Deadzone.LowerBoundUs,1100);
quiet=actual.LevelsUs>1000 & actual.LevelsUs<=1100 & actual.Directions=="Ascending";
verifyLessThan(testCase,max(actual.HoldEnds(quiet)-actual.HoldStarts(quiet)+1),plan.SamplesPerLevel);
verifyFalse(testCase,any(result.Holds.Stable(quiet)));
end

function testDescendingRestSkipsRemainingPoweredLevels(testCase)
[cfg,protocol,dynamics,plan]=fixture();
read=@(varargin) simulate("earlyRest",varargin{:});
[raw,actual,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);
down=actual.LevelsUs(actual.Directions=="Descending");
verifyEqual(testCase,min(down),1130);
lastPowered=find(raw.u~=1000,1,'last');
verifyEqual(testCase,raw.u(lastPowered),1130);
verifyEqual(testCase,raw.u(lastPowered+1:end),repmat(1000,numel(raw.u)-lastPowered,1));
verifyGreaterThanOrEqual(testCase,numel(raw.u)-lastPowered,plan.SamplesPerLevel);
verifyTrue(testCase,contains(status.Reason,'reached hanging rest'));
end

function testConfiguredExcursionOverridesAngleTargetsAndAppearsInLogs(testCase)
[cfg,protocol,dynamics,plan]=fixture();
cfg.safeStep.maximumExcursionFromHangingDegrees=35;
read=@(varargin) simulate("normal",varargin{:});
log=evalc('[raw,~,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);');
verifyEqual(testCase,max(double(raw.u)),1135);
verifyFalse(testCase,status.AngleLimitReached);
verifyTrue(testCase,contains(log,'ASC 1135 us -> 35.00° (0.6109 rad) / 35.0° (0.6109 rad)'));
verifyTrue(testCase,contains(log,'DESC 1105 us -> 5.00° (0.0873 rad) / 35.0° (0.6109 rad)'));
end

function testTargetProbeUsesOnlyApproachProbeAndReturn(testCase)
[cfg,protocol,dynamics,~]=fixture();
plan=AeropendulumEquilibriumRefinement.probe_plan(cfg,dynamics,1110,1115);
read=@(varargin) simulate("normal",varargin{:});
[raw,actual,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);
verifyFalse(testCase,status.AngleLimitReached);
verifyEqual(testCase,unique(double(raw.u)),[1000;1110;1115]);
verifyTrue(testCase,any(actual.LevelsUs==1115 & actual.Directions=="Ascending"));
verifyEqual(testCase,raw.u(end),1000);
end

function testTargetCrossingCompletesHoldBeforeDescending(testCase)
[cfg,protocol,dynamics,plan]=fixture();
read=@(varargin) simulate("crossing",varargin{:});
[raw,actual,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);
verifyFalse(testCase,status.AngleLimitReached);
verifyTrue(testCase,contains(status.Reason,'reached hanging rest'));
verifyEqual(testCase,raw.u(end),1000);
verifyEqual(testCase,max(double(raw.u)),1120);
index=find(actual.LevelsUs==1120 & actual.Directions=="Ascending",1);
verifyGreaterThanOrEqual(testCase,actual.HoldEnds(index)-actual.HoldStarts(index)+1,plan.SamplesPerLevel);
end

function testNonfiniteFilteredSampleRequestsMotorOff(testCase)
[cfg,protocol,dynamics,plan]=fixture();
read=@(varargin) simulate("nonfinite",varargin{:});
[raw,~,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);
verifyTrue(testCase,status.AngleLimitReached);
verifyEqual(testCase,raw.u(end),1000);
verifyTrue(testCase,contains(status.Reason,'Nonfinite'));
end

function raw = simulate(mode,mcu,~,off,maximum,lead,command,observe,recover,~,reportProgress,optionName,closeOnStop)
assert(optionName=="CloseOnStop" && closeOnStop);
assert(lead>=ceil(.5*mcu.sampleRateHz),'Simulation:ShortLead', ...
    'Live acquisition must leave the configured half-second streaming headroom.');
raw=struct('t',zeros(0,1),'u',zeros(0,1),'y',zeros(0,2));
recovery=[];
for k=1:maximum
    if isempty(recovery)
        if k==1, u=off; else, u=command(raw); end
    else
        u=recovery(1); recovery(1)=[];
    end
    angle=max(0,double(u)-1100);
    if mode=="crossing" && u>=1120, angle=50.5; end
    if mode=="earlyRest" && any(raw.u>=1150) && u<=1130, angle=.3; end
    if mode=="settling" && u==1120 && nnz(raw.u==u)<70
        angle=60-.5*nnz(raw.u==u);
    end
    pitch=1.6-deg2rad(angle);
    if mode=="nonfinite" && u>=1120, pitch=NaN; end
    raw.t(end+1,1)=(k-1)*20000;
    raw.u(end+1,1)=u;
    raw.y(end+1,:)=[pitch,100]; % Diagnostic angle must never control the sweep.
    if isempty(recovery) && observe(raw)
        if closeOnStop, break; end
        recovery=recover(raw);
    end
    reportProgress(k,maximum);
end
raw.requestedInput=raw.u;
end

function [cfg,protocol,dynamics,plan]=fixture()
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz=50;
cfg.safeStep.maximumExcursionFromHangingDegrees=50;
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
dynamics=struct('Tau',.1,'SettlingTime',.4,'InputDelay',.1);
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics);
end

function testFiniteSequenceStopsImmediatelyAtFilteredCeiling(testCase)
[raw,status,input,trip]=sequence_replay("ceiling");
verifyTrue(testCase,status.Rejected);
verifyEqual(testCase,numel(raw.t),trip);
verifyLessThan(testCase,numel(raw.t),numel(input));
end

function testFiniteSequenceRejectsNonfiniteFilteredSample(testCase)
[raw,status,~,trip]=sequence_replay("nonfinite");
verifyTrue(testCase,status.Rejected);
verifyEqual(testCase,numel(raw.t),trip);
verifyTrue(testCase,contains(status.Reason,'Nonfinite'));
end

function testFiniteSequencePreservesCommandsAndIgnoresDiagnosticNaNs(testCase)
[raw,status,input,~]=sequence_replay("normal");
verifyFalse(testCase,status.Rejected);
verifyEqual(testCase,raw.u,input);
verifyTrue(testCase,all(isnan(raw.y(:,2))));
end

function [raw,status,input,trip]=sequence_replay(mode)
[cfg,protocol,~,~]=fixture();
input=[repmat(1000,150,1);repmat(1100,150,1)];
trip=170;
[raw,status]=AeropendulumEquilibriumAcquisition.capture_sequence( ...
    cfg,protocol,input,'protected sequence',1.6,@read);

    function run=read(~,~,initial,count,~,command,observe,~,~,~,optionName,closeOnStop)
        assert(optionName=="CloseOnStop" && closeOnStop);
        run=struct('t',zeros(0,1),'u',zeros(0,1),'y',zeros(0,2));
        for index=1:count
            if index<=numel(initial), value=initial(index); else, value=command(run); end
            output=1.6;
            if index==trip && mode=="ceiling"
                output=output-deg2rad(cfg.safeStep.maximumExcursionFromHangingDegrees+1);
            elseif index==trip && mode=="nonfinite"
                output=NaN;
            end
            run.t(end+1,1)=index;
            run.u(end+1,1)=value;
            run.y(end+1,:)=[output NaN];
            if observe(run), return; end
        end
    end
end

function testTooSmallStepRetriesOnlyHigherStableMeasuredCommands(testCase)
[result,evidence,commands,rests,~]=retry_fixture("small");
verifyEqual(testCase,commands,[1085;1090]);
verifyEqual(testCase,rests,2);
verifyEqual(testCase,result.StepCommand,1090);
verifyEqual(testCase,numel(evidence.stepAttempts),2);
verifyEqual(testCase,evidence.stepAttempts{1}.Failure.Identifier,'SystemDynamics:StepResponseTooSmall');
verifyTrue(testCase,all(isnan(evidence.stepAttempts{2}.RawRun.y(:,2))));
end

function testStepProtectionStopsWithoutIncreasingCommand(testCase)
[~,evidence,commands,rests,failure]=retry_fixture("protection");
verifyEqual(testCase,failure,'AeropendulumDynamics:CaptureRejected');
verifyEqual(testCase,commands,1085);
verifyEqual(testCase,rests,1);
verifyTrue(testCase,evidence.stepAttempts{1}.Status.Rejected);
verifyNotEmpty(testCase,evidence.stepAttempts{1}.RawRun);
end

function testPoorFitDoesNotTriggerHigherStep(testCase)
[~,~,commands,~,failure]=retry_fixture("poor fit");
verifyEqual(testCase,failure,'SystemDynamics:PoorSopdtFit');
verifyEqual(testCase,commands,1085);
end

function testStepRetryExhaustsMeasuredCoverageWithoutExtrapolating(testCase)
[~,evidence,commands,rests,failure]=retry_fixture("all small");
verifyEqual(testCase,failure,'SystemDynamics:StepResponseTooSmall');
verifyEqual(testCase,commands,[1085;1090;1110]);
verifyEqual(testCase,rests,3);
verifyEqual(testCase,numel(evidence.stepAttempts),3);
end

function [result,evidence,commands,rests,failure]=retry_fixture(mode)
[cfg,protocol,~,~]=fixture();
map=struct('ReferenceStable',true,'Deadzone',struct('Confirmed',true), ...
    'Holds',table(repmat("Ascending",5,1),[1080;1090;1100;1110;1120], ...
    [10;20;30;45;55],[true;true;false;true;true], ...
    'VariableNames',{'Direction','CommandUs','AngleFromHangingDegrees','Stable'}));
path=string(tempname)+".mat";
save(path,'cfg');
cleanup=onCleanup(@() delete(path));
commands=zeros(0,1);rests=0;analyses=0;result=[];failure='';
guard=AeropendulumBaselineGuard(deg2rad(.5),60,@rest);
try
    [result,~]=AeropendulumEquilibriumAcquisition.fit_step(cfg,protocol,map,guard,path,@read,@analyze);
catch trialError
    failure=trialError.identifier;
end
evidence=load(path,'stepAttempts');

    function raw=rest(~,~,input,~)
        rests=rests+1;
        raw=struct('t',(0:numel(input)-1)'/cfg.mcu.sampleRateHz*1e6, ...
            'u',input,'y',[repmat(1.6,numel(input),1),nan(numel(input),1)]);
    end
    function raw=read(~,~,initial,count,~,command,observe,~,~,~,optionName,closeOnStop)
        assert(optionName=="CloseOnStop" && closeOnStop);
        commands(end+1,1)=max(double(initial));
        raw=struct('t',zeros(0,1),'u',zeros(0,1),'y',zeros(0,2));
        for index=1:count
            if index<=numel(initial), value=initial(index); else, value=command(raw); end
            output=1.6;
            if mode=="protection" && value>1000
                output=1.6-deg2rad(cfg.safeStep.maximumExcursionFromHangingDegrees+1);
            end
            raw.t(end+1,1)=(index-1)/cfg.mcu.sampleRateHz*1e6;
            raw.u(end+1,1)=value;
            raw.y(end+1,:)=[output NaN];
            if observe(raw), return; end
        end
    end
    function dynamics=analyze(dataset)
        analyses=analyses+1;
        if mode=="all small" || (mode=="small" && analyses==1)
            error('SystemDynamics:StepResponseTooSmall','Synthetic unresolvable response.');
        elseif mode=="poor fit"
            error('SystemDynamics:PoorSopdtFit','Synthetic poor fit.');
        end
        dynamics=struct('StepCommand',dataset.StepCommand);
    end
end
