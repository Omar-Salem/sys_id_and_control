function tests=test_ringdown_mechanics
tests=functiontests(localfunctions);
end

function testTrainingRecoversMechanicsAndPredictsHeldOutAmplitude(testCase)
[cfg,trials,folder]=fixture(24);
cleanup=onCleanup(@() rmdir(folder,'s'));
mechanics=AeropendulumRingdown.fit_mechanics(cfg,trials);
verifyTrue(testCase,mechanics.Accepted);
verifyEqual(testCase,mechanics.DampingPerSecond,1.2,'AbsTol',1e-5);
verifyEqual(testCase,mechanics.GravityPerSecondSquared,24,'AbsTol',1e-5);
verifyLessThan(testCase,max(mechanics.NormalizedRmseByTrial),1e-5);
end

function testValidatedResultsReuseWithoutHardwareAndIgnorePoweredStepSettings(testCase)
[cfg,trials,folder]=fixture(24);
cleanup=onCleanup(@() rmdir(folder,'s'));
cfg.validation.ringdown.trialCount=numel(trials);
mechanics=AeropendulumRingdown.fit_mechanics(cfg,trials);
AeropendulumRingdown.save_results(cfg,trials,mechanics,folder);
cfg.safeStep.maximumExcursionFromHangingDegrees=40;
[reusedTrials,reusedMechanics]=AeropendulumRingdown.run(cfg,[],folder, ...
    @() error('Test:UnexpectedAcquisition','Cached results must skip hardware.'), ...
    @() error('Test:UnexpectedPrompt','Cached results must skip prompts.'));
verifyEqual(testCase,reusedTrials,trials);
verifyEqual(testCase,reusedMechanics,mechanics);
end

function testFailedMechanicsCannotBeSavedForReuse(testCase)
[cfg,trials,folder]=fixture(30);
cleanup=onCleanup(@() rmdir(folder,'s'));
mechanics=AeropendulumRingdown.fit_mechanics(cfg,trials);
verifyError(testCase,@() AeropendulumRingdown.save_results(cfg,trials,mechanics,folder), ...
    'Ringdown:UnvalidatedResults');
verifyFalse(testCase,isfile(fullfile(folder,'aeropendulum_ringdown_results.mat')));
end

function testHeldOutDisagreementCannotRetuneTrainingParameters(testCase)
[cfg,trials,folder]=fixture(30);
cleanup=onCleanup(@() rmdir(folder,'s'));
mechanics=AeropendulumRingdown.fit_mechanics(cfg,trials);
verifyFalse(testCase,mechanics.Accepted);
verifyEqual(testCase,mechanics.GravityPerSecondSquared,24,'AbsTol',1e-5);
verifyGreaterThan(testCase,mechanics.NormalizedRmseByTrial(2),mechanics.MaximumNormalizedRmse);
end

function testPoweredEchoRejectsMechanicalEvidence(testCase)
[cfg,trials,folder]=fixture(24);
cleanup=onCleanup(@() rmdir(folder,'s'));
saved=load(trials(1).Path);
saved.rawRun.u(50)=1100;
save(trials(1).Path,'-struct','saved');
verifyError(testCase,@() AeropendulumRingdown.fit_mechanics(cfg,trials),'Ringdown:PoweredCapture');
end

function testExcludedReleaseRegionDoesNotAffectMechanicalFit(testCase)
[cfg,trials,folder]=fixture(24);
cleanup=onCleanup(@() rmdir(folder,'s'));
saved=load(trials(1).Path);
first=saved.result.FitStartIndex;
saved.rawRun.y(1:first-1,1)=saved.rawRun.y(1:first-1,1)+.2*sin((1:first-1)');
save(trials(1).Path,'-struct','saved');
mechanics=AeropendulumRingdown.fit_mechanics(cfg,trials);
verifyTrue(testCase,mechanics.Accepted);
verifyEqual(testCase,mechanics.DampingPerSecond,1.2,'AbsTol',1e-5);
verifyEqual(testCase,mechanics.GravityPerSecondSquared,24,'AbsTol',1e-5);
end

function [cfg,trials,folder]=fixture(heldOutGravity)
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz=100;
folder=tempname;mkdir(folder);
trials=repmat(struct('Path',"",'Role',""),2,1);
for trial=1:2
    gravity=24;
    role="training";
    if trial==2, gravity=heldOutGravity;role="held-out"; end
    angle=zeros(1500,1);
    angle(1:2)=-.6*trial;
    dt=1/cfg.mcu.sampleRateHz;
    for k=3:numel(angle)
        angle(k)=2*angle(k-1)-angle(k-2)-1.2*dt*(angle(k-1)-angle(k-2)) ...
            -gravity*dt^2*sin(angle(k-1));
    end
    rawRun=struct('t',uint32((0:numel(angle)-1)'*dt*1e6), ...
        'u',repmat(1000,numel(angle),1),'y',[1.6+angle,nan(size(angle))]);
    result=struct('Usable',true,'ReleaseIndex',1,'FitStartIndex',20,'BaselineRadians',1.6);
    path=fullfile(folder,sprintf('trial%d.mat',trial));
    save(path,'cfg','rawRun','result');
    trials(trial)=struct('Path',string(path),'Role',role);
end
end

function testFailedAttemptsRepeatBeforeAdvancingAndHeldOutStaysFrozen(testCase)
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz=100;
cfg.validation.ringdown.trialCount=3;
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
folder=tempname;mkdir(folder);
oldVisibility=get(groot,'defaultFigureVisible');
set(groot,'defaultFigureVisible','off');
cleanup=onCleanup(@() clean_trial(folder,oldVisibility));
calls=0;
prompts=strings(0,1);
[trials,mechanics]=AeropendulumRingdown.run(cfg,protocol,folder,@read,@repeat);
verifyEqual(testCase,calls,6);
verifyEqual(testCase,numel(prompts),3);
verifyTrue(testCase,contains(prompts(1),'trial 1'));
verifyTrue(testCase,contains(prompts(2),'trial 2'));
verifyTrue(testCase,contains(prompts(3),'trial 3'));
verifyTrue(testCase,mechanics.Accepted);
verifyEqual(testCase,numel(dir(fullfile(folder,'aeropendulum_guided_ringdown_*.mat'))),6);
training=load(trials(2).Path,'candidateMechanics');
verifyEqual(testCase,mechanics.DampingPerSecond,training.candidateMechanics.DampingPerSecond);
verifyEqual(testCase,mechanics.GravityPerSecondSquared,training.candidateMechanics.GravityPerSecondSquared);

    function answer=repeat(prompt)
        prompts(end+1,1)=string(prompt);
        answer='r';
    end
    function raw=read(~,~,off,~,~,~,observe,~,~,~,optionName,closeOnStop)
        assert(optionName=="CloseOnStop" && closeOnStop);
        calls=calls+1;
        gravity=24;
        if ismember(calls,[3 5]), gravity=40; end
        dt=1/cfg.mcu.sampleRateHz;
        time=(0:dt:35)';
        y=zeros(size(time));
        ramp=time>=2.5 & time<=3;
        y(ramp)=-2*(time(ramp)-2.5);
        first=find(time>=3,1);
        y(first:first+1)=-1;
        for k=first+2:numel(y)
            y(k)=2*y(k-1)-y(k-2)-1.2*dt*(y(k-1)-y(k-2))-gravity*dt^2*sin(y(k-1));
        end
        if calls==1, y(1)=NaN; end
        for k=20:20:numel(time)
            input=repmat(off,k,1);
            raw=struct('t',time(1:k)*1e6,'u',input,'requestedInput',input, ...
                'y',[1.6+y(1:k),nan(k,1)]);
            if observe(raw), return; end
        end
    end
end

function clean_trial(folder,visibility)
delete(findall(groot,'Type','figure'));
set(groot,'defaultFigureVisible',visibility);
rmdir(folder,'s');
end
