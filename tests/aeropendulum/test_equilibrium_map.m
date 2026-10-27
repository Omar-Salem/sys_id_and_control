function tests = test_equilibrium_map
tests = functiontests(localfunctions);
end

function testContinuousSweepsRespectBoundsAndDynamicsTiming(testCase)
[cfg,dynamics] = fixture();
plan = AeropendulumEquilibriumMap.plan(cfg,dynamics);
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
plan = AeropendulumEquilibriumMap.plan(cfg,dynamics);
verifyEqual(testCase,plan.WindowSampleCount,44);
verifyEqual(testCase,plan.SamplesPerLevel/cfg.mcu.sampleRateHz,3.52,'AbsTol',1e-12);
verifyLessThan(testCase,plan.ExpectedSeconds,290);
dynamics.BandwidthUpperConfidenceHz = .1;
verifyEqual(testCase,AeropendulumEquilibriumMap.plan(cfg,dynamics),plan);
end

function testDeadzoneAndMappingShareFilteredCapture(testCase)
[cfg,dynamics] = fixture();
plan = AeropendulumEquilibriumMap.plan(cfg,dynamics);
result = AeropendulumEquilibriumMap.analyze(cfg,plan,response(cfg,plan));
verifyTrue(testCase,result.Deadzone.Confirmed);
verifyEqual(testCase,result.Deadzone.LowerBoundUs,1100);
verifyEqual(testCase,result.Deadzone.BreakawayCommandUs,1105);
verifyEqual(testCase,result.Deadzone.RequiredConsecutiveWindows,3);
end

function testNoMovementDoesNotConfirmDeadzone(testCase)
[cfg,dynamics] = fixture();
plan = AeropendulumEquilibriumMap.plan(cfg,dynamics);
raw = response(cfg,plan);
raw.y(:,1) = 1.6;
result = AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
verifyFalse(testCase,result.Deadzone.Confirmed);
verifyTrue(testCase,isnan(result.Deadzone.BreakawayCommandUs));
end

function testStableMeasuredTargetsAndDirectionalInterpolation(testCase)
[cfg,dynamics] = fixture();
plan = AeropendulumEquilibriumMap.plan(cfg,dynamics);
result = AeropendulumEquilibriumMap.analyze(cfg,plan,response(cfg,plan));
verifyTrue(testCase,result.ReferenceStable);
verifyEqual(testCase,result.Targets.AscendingCommandUs(1:2),[1115;1130]);
verifyEqual(testCase,result.Targets.DescendingCommandUs(1),1113,'AbsTol',1e-9);
verifyEqual(testCase,result.Targets.DescendingCommandUs(2),1128,'AbsTol',1e-9);
verifyTrue(testCase,contains(result.Targets.AscendingStatus(1),'Measured'));
verifyTrue(testCase,contains(result.Targets.DescendingStatus(2),'unverified'));
verifyEqual(testCase,result.Targets.AscendingCommandUs(3:4),[1145;1160]);
verifyTrue(testCase,all(contains(result.Targets.AscendingStatus(3:4),"Measured")));
verifyEqual(testCase,result.Targets.HysteresisCommandDifferenceUs(2:4),[2;2;2],'AbsTol',1e-9);
end

function testUnstableHoldsCannotBracketATarget(testCase)
[cfg,dynamics] = fixture();
plan = AeropendulumEquilibriumMap.plan(cfg,dynamics);
raw = response(cfg,plan);
level = find(plan.Directions=="Ascending" & plan.LevelsUs==1115);
indices = (level-1)*plan.SamplesPerLevel+(1:plan.SamplesPerLevel);
raw.y(indices,1) = raw.y(indices,1)+linspace(0,deg2rad(10),numel(indices))';
result = AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
verifyFalse(testCase,result.Holds.Stable(level));
verifyTrue(testCase,isnan(result.Targets.AscendingCommandUs(1)));
end

function testReferenceShiftRejectsCommandRecommendations(testCase)
[cfg,dynamics] = fixture();
plan = AeropendulumEquilibriumMap.plan(cfg,dynamics);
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
plan = AeropendulumEquilibriumMap.plan(cfg,dynamics);
result = AeropendulumEquilibriumMap.analyze(cfg,plan,response(cfg,plan));
verifyTrue(testCase,all(isnan(result.Targets.AscendingCommandUs(3:4))));
verifyEqual(testCase,result.Targets.AscendingStatus(4),"No stable bracket in measured range");
end

function testCaptureAndAnalysisAreSavedWithoutOperationalRawUse(testCase)
[cfg,dynamics] = fixture();
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
plan = AeropendulumEquilibriumMap.plan(cfg,dynamics);
path = [tempname '.mat'];cleanup = onCleanup(@() delete(path)); %#ok<NASGU>
read = @(actualCfg,~,actualPlan,~) simulated_capture(actualCfg,actualPlan);
result = AeropendulumEquilibriumMap.run(cfg,protocol,dynamics,path,read);
saved = load(path);
verifyEqual(testCase,saved.result,result);
verifyEqual(testCase,saved.deadzone,result.Deadzone);
verifyEqual(testCase,saved.rawRun.y(:,2),100*ones(numel(plan.Commands),1));
end

function testAngleStopSavesCaptureAndBlocksAnalysis(testCase)
[cfg,dynamics] = fixture();
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
path = [tempname '.mat']; cleanup = onCleanup(@() delete(path)); %#ok<NASGU>
read = @(actualCfg,~,plan,~) aborted_capture(actualCfg,plan);
verifyError(testCase,@() AeropendulumEquilibriumMap.run(cfg,protocol,dynamics,path,read), ...
    'EquilibriumMap:AngleLimit');
saved = load(path);
verifyTrue(testCase,saved.acquisitionStatus.AngleLimitReached);
verifyTrue(testCase,any(strcmp(fieldnames(saved),'rawRun')));
verifyFalse(testCase,any(strcmp(fieldnames(saved),'result')));
end

function [raw,plan,status] = aborted_capture(cfg,plan)
[raw,plan,status] = simulated_capture(cfg,plan);
status.AngleLimitReached = true;
status.Reason = "Simulated angle cutoff";
end

function testInsufficientCommandRangeFailsBeforeAcquisition(testCase)
[cfg,dynamics] = fixture();
cfg.actuators.upperLimit = 1005;
verifyError(testCase,@() AeropendulumEquilibriumMap.plan(cfg,dynamics),'EquilibriumMap:NoCommandRange');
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
cfg.mcu.sampleRateHz = 50;
dynamics = struct('Tau',.1,'SettlingTime',.4,'BandwidthHz',2,'BandwidthUpperConfidenceHz',2);
end
