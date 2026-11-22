function tests=test_powered_step_response
tests=functiontests(localfunctions);
end

function testArmWithActuatorLagRecoversTimingForEitherDirection(testCase)
cfg=fixture();dt=1/cfg.mcu.sampleRateHz;t=(0:dt:8)';start=1;
frequency=6;damping=.15;lag=.3;delay=.12;command=100;
for direction=[-1 1]
    gain=direction*.003;
    plant=tf(gain*frequency^2,[1 2*damping*frequency frequency^2])*tf(1,[lag 1]);
    plant.InputDelay=delay;
    y=-1.6+lsim(plant,command*double(t>=start),t,'zoh')+.00005*sin(2*pi*17*t);
    raw=struct('t',t*1e6,'y',[y,50*cos(t)]);
    result=AeropendulumStepResponseFitter(cfg).run(raw,command,start,7,dt);
    verifyEqual(testCase,result.Gain,gain,'RelTol',.03);
    verifyEqual(testCase,dcgain(tf(result.Model)),result.Gain,'RelTol',1e-10);
    verifyEqual(testCase,result.ActuatorTimeConstant,lag,'RelTol',.1);
    verifyEqual(testCase,result.NaturalFrequencyRadPerSecond,frequency,'RelTol',.03);
    verifyEqual(testCase,result.DampingRatio,damping,'RelTol',.1);
    verifyEqual(testCase,result.InputDelay,delay,'AbsTol',2*dt);
    verifyEqual(testCase,result.Tau,max(1/(frequency*damping),lag),'RelTol',.1);
    info=stepinfo(plant);
    verifyEqual(testCase,result.SettlingTime,info.SettlingTime,'RelTol',.05);
    verifyTrue(testCase,all(result.ShapeDiagnostics.Comparison.Passed));
    verifyLessThan(testCase,result.BandwidthLowerConfidenceHz,result.BandwidthUpperConfidenceHz);
end
end

function testLocalUpAndDownStepsRetainPoweredBaseline(testCase)
cfg=fixture();dt=1/cfg.mcu.sampleRateHz;t=(0:dt:7)';start=1;
plant=tf(.003*6^2,[1 2*.15*6 6^2])*tf(1,[.3 1]);plant.InputDelay=.12;
for delta=[-5 5]
    y=-.9+lsim(plant,delta*double(t>=start),t,'zoh')+.000002*sin(2*pi*17*t);
    raw=struct('t',t*1e6,'y',[y,50*cos(t)]);
    result=AeropendulumStepResponseFitter(cfg).run(raw,delta,start,6,dt);
    verifyEqual(testCase,result.YInitial,-.9,'AbsTol',1e-6);
    verifyEqual(testCase,result.Gain,.003,'RelTol',.03);
    verifyEqual(testCase,sign(result.YDelta),sign(delta));
    verifyTrue(testCase,all(result.ShapeDiagnostics.Comparison.Passed));
end
end

function testNoResolvedResponseIsRejected(testCase)
cfg=fixture();dt=1/cfg.mcu.sampleRateHz;t=(0:dt:6)';
raw=struct('t',t*1e6,'y',ones(size(t)));
verifyError(testCase,@() AeropendulumStepResponseFitter(cfg).run(raw,100,1,5,dt), ...
    'SystemDynamics:StepResponseTooSmall');
end

function cfg=fixture()
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz=200;
end
