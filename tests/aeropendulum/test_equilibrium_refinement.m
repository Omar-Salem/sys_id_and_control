function tests=test_equilibrium_refinement
tests=functiontests(localfunctions);
end

function testConfirmsOnlyMissingTargetAndResumesWithoutAcquisition(testCase)
[cfg,protocol,dynamics,evidence,path]=fixture(testCase);
refined=AeropendulumEquilibriumRefinement.run(cfg,protocol,dynamics,evidence,path,@capture);
verifyEqual(testCase,refined.Result.Targets.AscendingCommandUs(3),1156);
verifyEqual(testCase,refined.Result.Targets.AscendingCommandUs(1:2),evidence.Result.Targets.AscendingCommandUs(1:2));
verifyEqual(testCase,refined.Result.Targets.AscendingStatus(3),"Confirmed targeted hold");
verifyEqual(testCase,refined.rawRun,evidence.rawRun);
saved=load(path);verifyEqual(testCase,numel(saved.attempts),1);
verifyEqual(testCase,saved.attempts{1}.RawRun.y(:,2),100*ones(numel(saved.attempts{1}.RawRun.t),1));
resumed=AeropendulumEquilibriumRefinement.run(cfg,protocol,dynamics,evidence,path,@unexpected_capture);
verifyEqual(testCase,resumed.Result.Targets,refined.Result.Targets);
end

function testRetriesProbeWithoutRepeatingFullStaircase(testCase)
[cfg,protocol,dynamics,evidence,path]=fixture(testCase);
refined=AeropendulumEquilibriumRefinement.run(cfg,protocol,dynamics,evidence,path,@retry_capture);
verifyEqual(testCase,refined.Result.Targets.AscendingCommandUs(3),1157);
saved=load(path);verifyEqual(testCase,numel(saved.attempts),2);
verifyEqual(testCase,[saved.attempts{1}.CommandUs saved.attempts{2}.CommandUs],[1156 1157]);
verifyEqual(testCase,saved.attempts{2}.Plan.LevelsUs(2),1156);
end

function [raw,plan,status]=retry_capture(cfg,protocol,plan,dynamics)
[raw,plan,status]=capture(cfg,protocol,plan,dynamics);
raw.y(raw.u==1156,1)=1.6-deg2rad(43.9);
raw.y(raw.u==1157,1)=1.6-deg2rad(45.2);
end

function testCompleteCoverageDoesNotAcquire(testCase)
[cfg,protocol,dynamics,evidence,path]=fixture(testCase);
cfg.safeStep.maximumExcursionFromHangingDegrees=30;
refined=AeropendulumEquilibriumRefinement.run(cfg,protocol,dynamics,evidence,path,@unexpected_capture);
verifyEqual(testCase,refined.Result,evidence.Result);
end

function testInvalidOriginalReferenceDoesNotAcquire(testCase)
[cfg,protocol,dynamics,evidence,path]=fixture(testCase);
evidence.Result.ReferenceStable=false;
verifyError(testCase,@() AeropendulumEquilibriumRefinement.run(cfg,protocol,dynamics,evidence,path,@unexpected_capture), ...
    'EquilibriumRefinement:InvalidMap');
end

function testReferenceShiftSavesEvidenceAndRejectsConfirmation(testCase)
[cfg,protocol,dynamics,evidence,path]=fixture(testCase);
verifyError(testCase,@() AeropendulumEquilibriumRefinement.run(cfg,protocol,dynamics,evidence,path,@shifted_capture), ...
    'EquilibriumRefinement:ReferenceShift');
saved=load(path);verifyEqual(testCase,numel(saved.attempts),1);
verifyTrue(testCase,isnan(saved.evidence.Result.Targets.AscendingCommandUs(3)));
end

function testExcursionRejectsProbeWithoutCertifyingTarget(testCase)
[cfg,protocol,dynamics,evidence,path]=fixture(testCase);
verifyError(testCase,@() AeropendulumEquilibriumRefinement.run(cfg,protocol,dynamics,evidence,path,@excessive_capture), ...
    'EquilibriumRefinement:ExcursionReached');
saved=load(path);verifyEqual(testCase,numel(saved.attempts),1);
verifyTrue(testCase,isnan(saved.evidence.Result.Targets.AscendingCommandUs(3)));
end

function testMissingBracketNeverExtrapolates(testCase)
[cfg,protocol,dynamics,evidence,path]=fixture(testCase);
evidence.Result.Holds(evidence.Result.Holds.CommandUs==1160,:)=[];
verifyError(testCase,@() AeropendulumEquilibriumRefinement.run(cfg,protocol,dynamics,evidence,path,@unexpected_capture), ...
    'EquilibriumRefinement:NoBracket');
end

function testChangedMeasurementConfigurationRejectsCheckpoint(testCase)
[cfg,protocol,dynamics,evidence,path]=fixture(testCase);
AeropendulumEquilibriumRefinement.run(cfg,protocol,dynamics,evidence,path,@capture);
cfg.mcu.sampleRateHz=100;
verifyError(testCase,@() AeropendulumEquilibriumRefinement.run(cfg,protocol,dynamics,evidence,path,@unexpected_capture), ...
    'EquilibriumRefinement:StaleCheckpoint');
end

function [raw,plan,status]=capture(cfg,~,plan,~)
u=double(plan.Commands);
angles=interp1([1000 1100 1130 1155 1160],[0 15 30 43.8 49.8],u,'linear');
raw=struct('t',(0:numel(u)-1)'/cfg.mcu.sampleRateHz*1e6,'u',u, ...
    'y',[1.6-deg2rad(angles),100*ones(size(u))]);
status=struct('AngleLimitReached',false,'Reason',"Simulated probe");
end

function [raw,plan,status]=shifted_capture(cfg,protocol,plan,dynamics)
[raw,plan,status]=capture(cfg,protocol,plan,dynamics);
raw.y(:,1)=raw.y(:,1)+.02;
end

function [raw,plan,status]=excessive_capture(cfg,protocol,plan,dynamics)
[raw,plan,status]=capture(cfg,protocol,plan,dynamics);
raw.y(raw.u==1156,1)=1.6-deg2rad(cfg.controller.maximumAngleDegrees+1);
end

function varargout=unexpected_capture(varargin) %#ok<STOUT,INUSD>
error('Fixture:UnexpectedCapture','No acquisition should occur.');
end

function [cfg,protocol,dynamics,evidence,path]=fixture(testCase)
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz=50;cfg.safeStep.maximumExcursionFromHangingDegrees=50;
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
dynamics=struct('Tau',.1,'SettlingTime',.4,'InputDelay',.1);
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics, ...
    double(signals.ActuatorInput.lower_limit(cfg.actuators))+AeropendulumEquilibriumMap.settings().commandStepUs);
plan.LevelsUs=[1000;1100;1130;1155;1160;1155;1000];
plan.Directions=["Baseline";"Ascending";"Ascending";"Ascending";"Ascending";"Descending";"Return"];
plan.Commands=repelem(plan.LevelsUs,plan.SamplesPerLevel);
[raw,~,~]=capture(cfg,protocol,plan,dynamics);
result=AeropendulumEquilibriumMap.analyze(cfg,plan,raw);
result.Targets=table([15;30;45;60],[1130;1155;NaN;NaN],nan(4,1), ...
    repmat("Measured",4,1),repmat("Unmeasured",4,1),nan(4,1), ...
    'VariableNames',{'TargetFromHangingDegrees','AscendingCommandUs','DescendingCommandUs', ...
    'AscendingStatus','DescendingStatus','HysteresisCommandDifferenceUs'});
result.Holds.Stable(result.Holds.CommandUs==1160)=false;
result.Targets.AscendingCommandUs(3)=NaN;
result.Targets.AscendingStatus(3)="No stable bracket in measured range";
evidence=struct('Result',result,'rawRun',raw,'plan',plan);
path=[tempname '.mat'];testCase.addTeardown(@() delete_if_present(path));
end

function delete_if_present(path)
if isfile(path), delete(path); end
end
