function tests=test_repeated_deadzone
tests=functiontests(localfunctions);
end

function testSharedDiscoveryRepeatsAndIgnoresDiagnosticChannel(testCase)
[cfg,policy,path]=fixture();
cleanup=onCleanup(@() clean(path));
dynamics=struct('Gain',-.001,'InputDelay',.01,'Tau',.02);
discovery=DeadzoneDiscovery(policy,cfg,struct(),dynamics,@capture);
result=discovery.run();
verifyTrue(testCase,result.Summary.IsComplete);
verifyEqual(testCase,numel(result.Runs),5);
verifyEqual(testCase,result.Profile.ConfirmationCount,3);
verifyEqual(testCase,result.Sweeps.InputLevels(1:2),[1000;1080]);
verifyEqual(testCase,result.Sweeps.InputLevels(end),double(signals.ActuatorInput.upper_limit(cfg.actuators)));
verifyGreaterThan(testCase,result.RunSummaries{1}.Input(result.RunSummaries{1}.UpCount),1100);
verifyEqual(testCase,[result.Runs.UpBreakawayCommand],repmat(1095,1,5));
verifyEqual(testCase,[result.Runs.DownHoldCommand],repmat(1095,1,5));
saved=load(path,'result');
verifyEqual(testCase,saved.result.Summary,result.Summary);

    function raw=capture(~,~,input,~)
        output=-.003*max(0,double(input)-1090);
        raw=struct('t',(0:numel(input)-1)'/cfg.mcu.sampleRateHz, ...
            'u',input,'y',[output,nan(size(output))]);
    end
end

function testHoldAboveBreakawayIsAllowedOnlyForEsc(testCase)
[cfg,policy,path]=fixture();
cleanup=onCleanup(@() clean(path));
plan=DeadzonePlanner(policy,cfg,struct('Gain',-.001,'InputDelay',.01,'Tau',.02)).run();
analysis=DeadzoneAnalysis(cfg);
threshold=analysis.movement_threshold(zeros(10,1),.01,3);
run=analysis.make_result(1,1150,threshold,plan.Sweeps);
run.UpBreakawayCommand=1090;
run.DownHoldCommand=1100;
run.DownDropoutCommand=1090;
run.HysteresisCommand=-10;
summary=struct('Input',[], 'Output',[], 'UpCount',0,'DownCount',0);
result=analysis.summarize(plan,repmat(run,5,1),repmat({summary},5,1));
verifyTrue(testCase,result.Summary.IsComplete);
plan.Profile.RequireBreakawayAboveHold=true;
result=analysis.summarize(plan,repmat(run,5,1),repmat({summary},5,1));
verifyFalse(testCase,result.Summary.IsComplete);
end

function testMissingRepeatIsRejectedAfterSaving(testCase)
[~,policy,path]=fixture();
cleanup=onCleanup(@() clean(path));
result=struct('Summary',struct('IsComplete',false));
verifyError(testCase,@() policy.handle_result([],result),'AeropendulumDeadzone:Incomplete');
saved=load(path,'result');
verifyFalse(testCase,saved.result.Summary.IsComplete);
end

function testQuietCapturesReuseRestButMovementRequiresNewCheck(testCase)
[cfg,~,path]=fixture();
cleanup=onCleanup(@() clean(path));
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
rests=0;
moved=false;
guard=AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees), ...
    cfg.validation.movementDiscovery.maximumRestWaitSeconds,@rest);
policy=AeropendulumDeadzonePolicy(struct('DiscoveryAttempts',{{}}),path,guard,@read);
input=repmat(1005,round(2*AeropendulumBaselineGuard.ObservationSeconds*cfg.mcu.sampleRateHz),1);
policy.acquire(cfg,protocol,input,'quiet one');
policy.acquire(cfg,protocol,input,'quiet two');
verifyEqual(testCase,rests,1);
moved=true;
policy.acquire(cfg,protocol,input,'moving');
verifyEqual(testCase,rests,1);
moved=false;
policy.acquire(cfg,protocol,input,'after movement');
verifyEqual(testCase,rests,2);

    function raw=rest(~,~,commands,~)
        rests=rests+1;
        raw=make_run(commands,1.6);
    end
    function raw=read(~,~,initial,count,~,command,observe,~,~,~,~,~)
        commands=initial;
        while numel(commands)<count
            commands(end+1,1)=command([]);
        end
        angle=1.6;
        if moved, angle=angle-deg2rad(5); end
        raw=make_run(commands,angle);
        observe(raw);
    end
    function raw=make_run(commands,angle)
        raw=struct('t',(0:numel(commands)-1)'/cfg.mcu.sampleRateHz*1e6, ...
            'u',commands,'y',[repmat(angle,numel(commands),1),nan(numel(commands),1)]);
    end
end

function [cfg,policy,path]=fixture()
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
path=string(tempname)+".mat";
captures=cell(0,1);
save(path,'captures');
policy=AeropendulumDeadzonePolicy(struct('DiscoveryAttempts', ...
    {{struct('StepCommandUs',1090,'NoMovement',true), ...
      struct('StepCommandUs',1100,'NoMovement',false)}}),path,[],[]);
set(groot,'defaultFigureVisible','off');
end

function clean(path)
close all;
set(groot,'defaultFigureVisible','on');
if isfile(path), delete(path); end
end
