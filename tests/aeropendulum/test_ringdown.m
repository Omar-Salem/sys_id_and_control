function tests = test_ringdown
tests=functiontests(localfunctions);
end

function testAutomaticReleaseUsesMappedLiftThenMotorOff(testCase)
[cfg,~]=fixture(false);
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
dynamics=struct('Tau',.1,'SettlingTime',.4);
[raw,failure]=AeropendulumRingdown.capture_release( ...
    cfg,protocol,dynamics,1.6,1e-5,1120,20,3,@(varargin) simulate_release(false,varargin{:}));
verifyEqual(testCase,failure,"");
verifyEqual(testCase,unique(raw.u),[1000;1120]);
verifyEqual(testCase,raw.u(end),1000);
last=find(raw.u~=1000,1,'last');
verifyGreaterThanOrEqual(testCase,numel(raw.t)-last,3*cfg.mcu.sampleRateHz);
end

function testStableReleaseDoesNotRequireExactMappedAngle(testCase)
[cfg,~]=fixture(false);
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
dynamics=struct('Tau',.1,'SettlingTime',.4);
[raw,failure]=AeropendulumRingdown.capture_release( ...
    cfg,protocol,dynamics,1.6,1e-5,1120,30,3,@(varargin) simulate_release(false,varargin{:}));
verifyEqual(testCase,failure,"");
verifyEqual(testCase,raw.u(end),1000);
end

function testUnsettledLiftReturnsMotorOff(testCase)
[cfg,~]=fixture(false);
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
dynamics=struct('Tau',.1,'SettlingTime',.4);
[raw,failure]=AeropendulumRingdown.capture_release( ...
    cfg,protocol,dynamics,1.6,1e-5,1120,20,3,@(varargin) simulate_release(true,varargin{:}));
verifySubstring(testCase,failure,"did not settle");
verifyEqual(testCase,raw.u(end),1000);
end

function raw = simulate_release(drifting,mcu,~,off,maximum,~,command,observe,~,~,~,varargin)
raw=struct('t',zeros(0,1),'u',zeros(0,1),'y',zeros(0,2));
for index=1:maximum
    if index==1, u=off; else, u=command(raw); end
    raw.t(end+1,1)=(index-1)/mcu.sampleRateHz*1e6;
    raw.u(end+1,1)=u;
    raw.y(end+1,:)=[1.6-deg2rad(max(0,double(u)-1100)),100];
    if drifting && u>off, raw.y(end,1)=raw.y(end,1)-.001*index; end
    if observe(raw), break; end
end
raw.requestedInput=raw.u;
end

function testStationaryTailCannotSeedMechanics(testCase)
[cfg,runs]=fixture(false);
result=AeropendulumRingdown.analyze(cfg,runs,1.6,0,struct('NaturalFrequencyRadPerSecond',3));
verifyFalse(testCase,result.Usable);
verifyTrue(testCase,isnan(result.GravityGain));
end

function testPoweredDataIsRejected(testCase)
[cfg,runs]=fixture(false);runs{1}.u(:)=1100;
verifyError(testCase,@() AeropendulumRingdown.analyze(cfg,runs,1.6,0,struct('NaturalFrequencyRadPerSecond',3)),'Ringdown:PoweredCapture');
end

function testSyntheticDecayIdentifiesMechanicsAndHoldsOutRelease(testCase)
[cfg,runs]=fixture(true);
result=AeropendulumRingdown.analyze(cfg,runs,1.6,0,struct('NaturalFrequencyRadPerSecond',3));
assertTrue(testCase,result.Usable,result.Reason);
verifyEqual(testCase,result.GravityGain,9,'RelTol',.05);
verifyEqual(testCase,result.Damping,.3,'RelTol',.15);
verifyEqual(testCase,numel(result.Training.ExperimentName),2);
verifyEqual(testCase,numel(result.Validation.ExperimentName),1);
verifyTrue(testCase,isnan(result.MomentOfInertiaKgM2));
end

function testShortDecayDoesNotRequireMultiplePeaks(testCase)
[cfg,runs]=fixture(true);
for index=1:numel(runs)
    runs{index}.t=runs{index}.t(1:80);
    runs{index}.u=runs{index}.u(1:80,:);
    runs{index}.y=runs{index}.y(1:80,:);
end
result=AeropendulumRingdown.analyze(cfg,runs,1.6,0,struct('NaturalFrequencyRadPerSecond',3));
assertTrue(testCase,result.Usable,result.Reason);
verifyEqual(testCase,result.GravityGain,9,'RelTol',.1);
end

function [cfg,runs] = fixture(moving)
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id/plants/aeropendulum/config.json'));
cfg.mcu.sampleRateHz=50;
cfg.safeStep.maximumExcursionFromHangingDegrees=50;
cfg.identification.modelSelection.maximumFitIterations=20;
time=(0:1/50:18)';runs=cell(3,1);
for index=1:3
    angle=zeros(size(time));
    if moving
        [~,x]=ode45(@(~,x) [x(2);-9*sin(x(1))-.3*x(2)],time,[.15*index;0]);
        angle=x(:,1);
    end
    runs{index}=struct('t',time*1e6,'u',1000*ones(size(time)), ...
        'y',[1.6+angle,100*ones(size(time))]);
end
end
