function tests = test_equilibrium_map
tests = functiontests(localfunctions);
end

function testPoweredVibrationDoesNotUseMotorOffNoiseFloor(testCase)
[cfg,dynamics]=fixture();
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
raw=response(cfg,plan);
powered=raw.u>1100;
time=(0:numel(raw.u)-1)'/cfg.mcu.sampleRateHz;
raw.y(powered,1)=raw.y(powered,1)+deg2rad(.1)*sin(2*pi*10*time(powered));
result=AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
verifyTrue(testCase,result.ReferenceStable);
verifyTrue(testCase,result.Deadzone.Confirmed);
verifyTrue(testCase,all(result.Holds.Stable(result.Holds.CommandUs>1100)));
end

function testEachCaptureDiscoversItsOwnOutputDirection(testCase)
[cfg,dynamics]=fixture();
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics,1005);
raw=response(cfg,plan);
negative=AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
raw.y(:,1)=2*1.6-raw.y(:,1);
positive=AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
verifyEqual(testCase,negative.OutputDirection,-1);
verifyEqual(testCase,positive.OutputDirection,1);
verifyTrue(testCase,negative.Deadzone.Confirmed && positive.Deadzone.Confirmed);
verifyEqual(testCase,positive.Targets.AscendingCommandUs,negative.Targets.AscendingCommandUs);
verifyEqual(testCase,positive.Targets.TargetFromHangingDegrees,negative.Targets.TargetFromHangingDegrees,'AbsTol',1e-10);
end

function testLinearDriftCannotIncreasePoweredStabilityLimit(testCase)
[cfg,dynamics]=fixture();
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
raw=response(cfg,plan);
row=find(plan.Directions=="Ascending" & plan.LevelsUs==1120,1);
indices=reshape(((row-1)*plan.SamplesPerLevel+(1:plan.SamplesPerLevel))',[],1);
raw.y(indices,1)=raw.y(indices,1)+deg2rad(linspace(0,2,numel(indices)))';
result=AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
verifyFalse(testCase,result.Holds.Stable(row));
end

function testReferenceReturnUsesConfiguredRestTolerance(testCase)
[cfg,dynamics]=fixture();
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
raw=response(cfg,plan);
indices=numel(raw.u)-plan.SamplesPerLevel+(1:plan.SamplesPerLevel);
restTolerance=cfg.validation.movementDiscovery.maximumRestSpanDegrees;
raw.y(indices,1)=raw.y(indices,1)+deg2rad(restTolerance* ...
    linspace(0,.8,numel(indices)))';
result=AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
verifyTrue(testCase,result.ReferenceStable);
verifyTrue(testCase,result.Deadzone.Confirmed);
raw.y(indices,1)=raw.y(indices,1)+deg2rad(restTolerance* ...
    linspace(0,2,numel(indices)))';
result=AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
verifyFalse(testCase,result.ReferenceStable);
verifyFalse(testCase,result.Deadzone.Confirmed);
end

function testDetectionScalesWithFilteredBaselineNoise(testCase)
[cfg,~]=fixture();
noise=repmat([-1;0;1;0],30,1)*1e-5;
first=AeropendulumEquilibriumMap.baseline_limits(cfg,1.6+noise);
second=AeropendulumEquilibriumMap.baseline_limits(cfg,1.6+2*noise);
verifyEqual(testCase,second.MovementThresholdRadians,2*first.MovementThresholdRadians,'RelTol',1e-8);
verifyLessThan(testCase,first.MovementThresholdRadians,deg2rad(.5));
verifyError(testCase,@() AeropendulumEquilibriumMap.baseline_limits(cfg,linspace(1,2,100)'), ...
    'AeropendulumBaseline:NotAtRest');
end

function testDiscoveryPlanNeedsNoFittedDynamics(testCase)
[cfg,~]=fixture();
plan=AeropendulumEquilibriumAcquisition.plan(cfg,[], ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
verifyEqual(testCase,plan.SettlingSampleCount,5*cfg.mcu.sampleRateHz);
verifyEqual(testCase,plan.WindowSampleCount,cfg.mcu.sampleRateHz);
verifyEqual(testCase,plan.SamplesPerLevel,8*cfg.mcu.sampleRateHz);
end

function testStepUsesLowestMappedTargetBelowExcursionCeiling(testCase)
[cfg,~]=fixture();
cfg.safeStep.maximumExcursionFromHangingDegrees=40;
map=step_map();
map.Holds.AngleFromHangingDegrees(2)=50;
verifyEqual(testCase,AeropendulumEquilibriumMap.step_command(cfg,map),1103);
map.Holds.Stable(2)=false;
verifyError(testCase,@() AeropendulumEquilibriumMap.step_command(cfg,map), ...
    'EquilibriumMap:MissingStepCoverage');
end

function testStepRejectsExtrapolationAndUnstableReference(testCase)
[cfg,~]=fixture();
cfg.safeStep.maximumExcursionFromHangingDegrees=80;
map=step_map();
map.Holds.AngleFromHangingDegrees=[20;30;20;30];
verifyError(testCase,@() AeropendulumEquilibriumMap.step_command(cfg,map), ...
    'EquilibriumMap:MissingStepCoverage');
map.ReferenceStable=false;
verifyError(testCase,@() AeropendulumEquilibriumMap.step_command(cfg,map), ...
    'EquilibriumMap:UnusableStepMap');
end

function map = step_map()
holds=table(["Ascending";"Ascending";"Descending";"Descending"], ...
    [1100;1125;1090;1110],[10;30;10;30],true(4,1), ...
    'VariableNames',{'Direction','CommandUs','AngleFromHangingDegrees','Stable'});
map=struct('Holds',holds,'ReferenceStable',true,'Deadzone',struct('Confirmed',true), ...
    'Targets',table(15,'VariableNames',{'TargetFromHangingDegrees'}));
end

function testContinuousSweepsRespectBoundsAndDynamicsTiming(testCase)
[cfg,dynamics] = fixture();
plan = AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
verifyEqual(testCase,plan.CommandBoundsUs,[1005 1200]);
verifyEqual(testCase,plan.LevelsUs(plan.Directions=="Ascending"),[1005:5:1200]');
verifyEqual(testCase,plan.LevelsUs(plan.Directions=="Descending"),[1200:-5:1005]');
verifyGreaterThanOrEqual(testCase,min(double(plan.Commands)),1000);
verifyLessThanOrEqual(testCase,max(double(plan.Commands)),1200);
verifyEqual(testCase,plan.SettlingSampleCount,ceil(dynamics.SettlingTime*cfg.mcu.sampleRateHz));
verifyEqual(testCase,plan.WindowSampleCount,max(8,ceil(dynamics.Tau*cfg.mcu.sampleRateHz/3)));
verifyLessThan(testCase,plan.SamplesPerLevel/cfg.mcu.sampleRateHz,1);
end

function testTimingScalesWithDynamicsWithoutSpectralHolds(testCase)
[cfg,dynamics] = fixture();
cfg.mcu.sampleRateHz = 200;
dynamics.Tau = .65;
dynamics.SettlingTime = 2.86;
plan = AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
verifyEqual(testCase,plan.WindowSampleCount,44);
verifyEqual(testCase,plan.SamplesPerLevel/cfg.mcu.sampleRateHz,3.52,'AbsTol',1e-12);
verifyLessThan(testCase,plan.ExpectedSeconds,290);
dynamics.BandwidthUpperConfidenceHz = .1;
verifyEqual(testCase,AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs),plan);
end

function testDeadzoneAndMappingShareFilteredCapture(testCase)
[cfg,dynamics] = fixture();
plan = AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
result = AeropendulumEquilibriumMap.analyze(cfg,plan,response(cfg,plan));
verifyTrue(testCase,result.Deadzone.Confirmed);
verifyEqual(testCase,result.Deadzone.LowerBoundUs,1100);
verifyEqual(testCase,result.Deadzone.BreakawayCommandUs,1105);
verifyEqual(testCase,result.Deadzone.RequiredConsecutiveWindows,3);
end

function testNoMovementDoesNotConfirmDeadzone(testCase)
[cfg,dynamics] = fixture();
plan = AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
raw = response(cfg,plan);
raw.y(:,1) = 1.6;
result = AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
verifyFalse(testCase,result.Deadzone.Confirmed);
verifyTrue(testCase,isnan(result.Deadzone.BreakawayCommandUs));
end

function testStableMeasuredTargetsAndDirectionalInterpolation(testCase)
[cfg,dynamics] = fixture();
plan = AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
result = AeropendulumEquilibriumMap.analyze(cfg,plan,response(cfg,plan));
verifyTrue(testCase,result.ReferenceStable);
expected=(5:5:cfg.safeStep.maximumExcursionFromHangingDegrees)';
verifyEqual(testCase,result.Targets.TargetFromHangingDegrees,expected,'AbsTol',1e-9);
verifyEqual(testCase,result.Targets.AscendingCommandUs,1100+expected);
verifyEqual(testCase,result.Targets.DescendingCommandUs,1098+expected,'AbsTol',1e-9);
verifyTrue(testCase,all(contains(result.Targets.AscendingStatus,"Measured")));
end

function testSettledReversalRejectsMap(testCase)
[cfg,dynamics]=fixture();
cfg.safeStep.maximumExcursionFromHangingDegrees=43;
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics,1120);
raw=response(cfg,plan);
row=find(plan.Directions=="Ascending" & ismember(plan.LevelsUs,[1130 1135]));
indices=reshape(((row-1)*plan.SamplesPerLevel+(1:plan.SamplesPerLevel))',[],1);
raw.y(indices,1)=1.6-deg2rad(24);
verifyError(testCase,@() AeropendulumEquilibriumMap.analyze(cfg,plan,raw), ...
    'EquilibriumMap:NonmonotonicResponse');
end

function testCumulativeDeclineRejectsMap(testCase)
[cfg,dynamics]=fixture();
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics,1120);
raw=response(cfg,plan);
off=raw.u==1000;
raw.y(off,1)=raw.y(off,1)+1e-4*sin((1:nnz(off))');
limits=AeropendulumEquilibriumMap.baseline_limits(cfg,raw.y(1:plan.SamplesPerLevel,1));
tolerance=rad2deg(limits.MovementThresholdRadians);
for index=0:3
    row=find(plan.Directions=="Ascending" & plan.LevelsUs==1120+5*index);
    indices=(row-1)*plan.SamplesPerLevel+(1:plan.SamplesPerLevel);
    raw.y(indices,1)=1.6-deg2rad(20-.75*index*tolerance);
end
verifyError(testCase,@() AeropendulumEquilibriumMap.analyze(cfg,plan,raw), ...
    'EquilibriumMap:NonmonotonicResponse');
end

function testCrossingHangingRejectsMap(testCase)
[cfg,dynamics]=fixture();
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics,1120);
raw=response(cfg,plan);
wrong=raw.u>=1125;
raw.y(wrong,1)=3.2-raw.y(wrong,1);
verifyError(testCase,@() AeropendulumEquilibriumMap.analyze(cfg,plan,raw), ...
    'EquilibriumMap:WrongResponseDirection');
end

function testDescendingReversalRejectsMap(testCase)
[cfg,dynamics]=fixture();
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics,1120);
raw=response(cfg,plan);
row=find(plan.Directions=="Descending" & plan.LevelsUs==1130);
indices=(row-1)*plan.SamplesPerLevel+(1:plan.SamplesPerLevel);
raw.y(indices,1)=1.6-deg2rad(10);
verifyError(testCase,@() AeropendulumEquilibriumMap.analyze(cfg,plan,raw), ...
    'EquilibriumMap:NonmonotonicResponse');
end

function testPlateausAndNoiseSizedReversalsRemainUsable(testCase)
[cfg,dynamics]=fixture();
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics,1120);
raw=response(cfg,plan);
for command=[1125 1130]
    row=find(plan.Directions=="Ascending" & plan.LevelsUs==command);
    indices=(row-1)*plan.SamplesPerLevel+(1:plan.SamplesPerLevel);
    raw.y(indices,1)=1.6-deg2rad(20)+ ...
        1e-5*sin((1:numel(indices))');
end
result=AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
verifyTrue(testCase,result.ReferenceStable);
verifyTrue(testCase,all(result.Holds.Stable(ismember(result.Holds.CommandUs,[1125 1130]))));
end

function testUnstableHoldsCannotBracketATarget(testCase)
[cfg,dynamics] = fixture();
plan = AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
raw = response(cfg,plan);
level = find(plan.Directions=="Ascending" & plan.LevelsUs==1115);
indices = (level-1)*plan.SamplesPerLevel+(1:plan.SamplesPerLevel);
raw.y(indices,1) = raw.y(indices,1)+linspace(0,deg2rad(10),numel(indices))';
result = AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
verifyFalse(testCase,result.Holds.Stable(level));
verifyFalse(testCase,any(result.Targets.AscendingCommandUs==1115));
end

function testReferenceShiftRejectsCommandRecommendations(testCase)
[cfg,dynamics] = fixture();
plan = AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
raw = response(cfg,plan);
raw.y(end-plan.SamplesPerLevel+1:end,1) = 1.6+deg2rad(3);
result = AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
verifyFalse(testCase,result.ReferenceStable);
verifyFalse(testCase,result.Deadzone.Confirmed);
verifyTrue(testCase,all(isnan(result.Targets.AscendingCommandUs)));
end

function testMissingAngleCoverageIsNotExtrapolated(testCase)
[cfg,dynamics] = fixture();
cfg.actuators.upperLimit = 1133;
plan = AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
result = AeropendulumEquilibriumMap.analyze(cfg,plan,response(cfg,plan));
verifyEqual(testCase,max(result.Targets.TargetFromHangingDegrees),33,'AbsTol',1e-9);
verifyEqual(testCase,max(result.Targets.AscendingCommandUs),1133);
end

function testAnalysisExcludesRawDiagnosticChannel(testCase)
[cfg,dynamics]=fixture();
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
[raw,plan,~]=simulated_capture(cfg,plan);
result=AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
verifyTrue(testCase,result.ReferenceStable);
verifyTrue(testCase,result.Deadzone.Confirmed);
verifyEqual(testCase,raw.y(:,2),100*ones(numel(plan.Commands),1));
end

function testInsufficientCommandRangeFailsBeforeAcquisition(testCase)
[cfg,dynamics] = fixture();
cfg.actuators.upperLimit = 1005;
verifyError(testCase,@() AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs),'EquilibriumMap:NoCommandRange');
end

function [raw,plan,status] = simulated_capture(cfg,plan)
raw = response(cfg,plan);
status = struct('AngleLimitReached',false,'Reason',"Simulated capture");
end

function raw = response(cfg,plan)
angles = zeros(size(plan.LevelsUs));
up = plan.Directions=="Ascending";
down = plan.Directions=="Descending";
angles(up) = max(0,plan.LevelsUs(up)-1100);
angles(down) = max(0,plan.LevelsUs(down)-1100+2);
pitch = repelem(1.6-deg2rad(angles),plan.SamplesPerLevel);
raw = struct('t',(0:numel(pitch)-1)'/cfg.mcu.sampleRateHz*1e6, ...
    'u',double(plan.Commands),'y',[pitch,100*ones(size(pitch))]);
end

function [cfg,dynamics] = fixture()
root = fileparts(which('setup_sys_id_paths'));
cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
% Fixed synthetic range for the command and response expectations in this fixture.
cfg.actuators.lowerLimit=1000;
cfg.actuators.upperLimit=1200;
cfg.mcu.sampleRateHz = 50;
dynamics = struct('Tau',.1,'SettlingTime',.4,'BandwidthHz',2,'BandwidthUpperConfidenceHz',2);
end
