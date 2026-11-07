function tests = VelocityEstimatorComparisonTest
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root=fileparts(which('setup_sys_id_paths'));
source=fileread(fullfile(root,'sys_id','plants','dc_motor_velocity_diagnostics','open_loop','scripts', ...
    'run_dc_motor_velocity_estimator_comparison.m'));
folder=tempname;
mkdir(folder);
testCase.addTeardown(@() rmdir(folder,'s'));
addpath(folder);
testCase.addTeardown(@() rmpath(folder));
% Exercise script-local functions without executing its hardware acquisition.
starts=regexp(source,'(?m)^function ','start');
names=["calculate_run_metrics","observable_direction","find_sustained_crossing", ...
    "robust_sigma","median_or_nan","percentile_or_nan","output_span","build_run_summary","build_pairwise_disagreement", ...
    "validate_positive_scalar","build_ramp_profile","analyze_held_estimates","plot_encoder_diagnostics"];
for name=names
    first=regexp(source,['(?m)^function [^\n]*\<' char(name) '\('],'start','once');
    next=starts(starts>first);
    last=numel(source);
    if ~isempty(next), last=next(1)-1; end
    path=fullfile(folder,name+".m");
    file=fopen(path,'w');
    assert(file>=0,'Could not create offline test function.');
    fwrite(file,source(first:last));
    fclose(file);
end
end

function testOppositeCommandsAcrossZeroUseLastDrivenPhase(testCase)
metrics=measure([1 0 -1],[ones(20,1);zeros(20,1);-ones(20,1)]);
verifyEqual(testCase,metrics.ValidDirectionEvents,1);
verifyEqual(testCase,metrics.FailedDirectionEvents,0);
verifyEqual(testCase,metrics.OppositeDirectionDetectionDelaySeconds,0);
end

function testImmediateReversalIsNotRejectedByEarlyWindow(testCase)
metrics=measure([1 -1],[ones(20,1);-ones(20,1)]);
verifyEqual(testCase,metrics.ValidDirectionEvents,1);
verifyEqual(testCase,metrics.OppositeDirectionDetectionDelaySeconds,0);
end

function testDelayedSustainedReversalHasExpectedDelay(testCase)
metrics=measure([1 -1],[ones(25,1);-ones(15,1)]);
verifyEqual(testCase,metrics.ValidDirectionEvents,1);
verifyEqual(testCase,metrics.OppositeDirectionDetectionDelaySeconds,.05,'AbsTol',1e-12);
end

function testUnsustainedOppositeSamplesDoNotCount(testCase)
metrics=measure([1 -1],[ones(20,1);repmat([-1;-1;1],6,1);1;1]);
verifyEqual(testCase,metrics.ValidDirectionEvents,0);
verifyEqual(testCase,metrics.FailedDirectionEvents,1);
end

function testUnobservedPriorDirectionDoesNotInventReversal(testCase)
metrics=measure([1 -1],[zeros(20,1);-ones(20,1)]);
verifyEqual(testCase,metrics.ValidDirectionEvents,0);
verifyEqual(testCase,metrics.FailedDirectionEvents,1);
end

function testQuantizedVariationIsVisibleWhenMadIsZero(testCase)
velocity=repmat([ones(45,1);4*ones(5,1)],2,1);
metrics=measure(1,velocity);
verifyEqual(testCase,metrics.SteadyMadSigmaP95RadPerSec,0);
verifyEqual(testCase,metrics.SteadyMeanDeviationRmsP95RadPerSec,.9,'AbsTol',1e-12);
verifyEqual(testCase,metrics.SteadyP05P95SpanP95RadPerSec,3);
verifyEqual(testCase,metrics.SteadyDistinctLevelsMaximum,2);
verifyEqual(testCase,metrics.SteadyDominantLevelFractionMedian,.9,'AbsTol',1e-12);
summary=build_run_summary("M method",{metrics});
verifySize(testCase,summary,[1 25]);
verifyEqual(testCase,summary.SteadyDistinctLevelsMaximum,2);
end

function testRoundoffDoesNotCreateDistinctLevels(testCase)
metrics=measure(1,ones(100,1)+linspace(-eps,eps,100)');
verifyEqual(testCase,metrics.SteadyDistinctLevelsMaximum,1);
verifyEqual(testCase,metrics.SteadyDominantLevelFractionMedian,1);
end

function testUnstableHoldsDoNotSupplySteadyMetrics(testCase)
metrics=measure(1,(1:100)');
verifyTrue(testCase,isnan(metrics.SteadyMeanDeviationRmsP95RadPerSec));
verifyTrue(testCase,isnan(metrics.SteadyDistinctLevelsMaximum));
end

function testStoppingDelayStartsAtCommandOff(testCase)
metrics=measure([1 0],[ones(25,1);zeros(15,1)]);
verifyEqual(testCase,metrics.ValidStopEvents,1);
verifyEqual(testCase,metrics.UnresolvedStopEvents,0);
verifyEqual(testCase,metrics.OutputStopDetectionDelaySeconds,.05,'AbsTol',1e-12);
end

function testStopWithoutNearZeroOutputIsUnresolved(testCase)
metrics=measure([1 0],ones(40,1));
verifyEqual(testCase,metrics.ValidStopEvents,0);
verifyEqual(testCase,metrics.UnresolvedStopEvents,1);
verifyTrue(testCase,isnan(metrics.OutputStopDetectionDelaySeconds));
end

function testInitialZeroHoldsDoNotInventStopEvents(testCase)
metrics=measure([0 0],zeros(40,1));
verifyEqual(testCase,metrics.ValidStopEvents,0);
verifyEqual(testCase,metrics.UnresolvedStopEvents,0);
end

function testLowCommandZerosAreMeasuredAndBracketedDropoutsTimed(testCase)
velocity=ones(100,1);velocity(21:25)=0;velocity(51:53)=.05;
metrics=measure(1,velocity);
verifyEqual(testCase,metrics.LowCommandZeroOutputFraction,.08,'AbsTol',1e-12);
verifyEqual(testCase,metrics.LowCommandCandidateZeroDropouts,2);
verifyEqual(testCase,metrics.LowCommandLongestCandidateZeroDropoutSeconds,.05,'AbsTol',1e-12);
verifyEqual(testCase,metrics.LowCommandMedianAbsVelocityRadPerSec,1);
end

function testAllZeroOutputDoesNotProveFalseZeroDropouts(testCase)
metrics=measure(1,zeros(100,1));
verifyEqual(testCase,metrics.LowCommandZeroOutputFraction,1);
verifyEqual(testCase,metrics.LowCommandCandidateZeroDropouts,0);
verifyTrue(testCase,isnan(metrics.LowCommandLongestCandidateZeroDropoutSeconds));
end

function testLowCommandSelectionExcludesHigherCommandsInBothDirections(testCase)
metrics=measure([1 2 -1 -2],[ones(25,1);zeros(25,1);-ones(25,1);zeros(25,1)]);
verifyEqual(testCase,metrics.LowCommandZeroOutputFraction,0);
verifyEqual(testCase,metrics.LowCommandMedianAbsVelocityRadPerSec,1);
end

function metrics=measure(commands,velocity)
fs=100;
count=numel(velocity)/numel(commands);
phases=repmat(struct('StartIndex',0,'EndIndex',0,'Command',0,'IsZeroCommand',false),numel(commands),1);
for k=1:numel(commands)
    phases(k)=struct('StartIndex',(k-1)*count+1,'EndIndex',k*count, ...
        'Command',commands(k),'IsZeroCommand',commands(k)==0);
end
run=struct('VelocityRadPerSec',velocity,'TimeSeconds',(0:numel(velocity)-1)'/fs);
metrics=calculate_run_metrics(run,phases,fs,1,.05,.1,.2,.1,.2,3);
end

function testSimultaneousDisagreementUsesSamplePairs(testCase)
first=struct("TimeSeconds",[0;1;2],"VelocityRadPerSec",[1;2;3]);
second=first;
second.VelocityRadPerSec=first.VelocityRadPerSec+2;
result=build_pairwise_disagreement(["T";"M";"Hybrid"],{first;second;first},1);
verifyEqual(testCase,result.SimultaneousSampleCount,[3;3;3]);
verifyEqual(testCase,result.RmsSignalDisagreementRadPerSec,[2;0;2]);
end

function testDiagnosticContractKeepsOnlyPrimaryOperational(testCase)
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_velocity_diagnostics', ...
    'config.json'));
verifyEqual(testCase,numel(cfg.outputs),25);
verifyEqual(testCase,config.SignalConfig.operational_output_indices(cfg),1);
verifyEqual(testCase,string(cfg.outputs(3).name),"filteredTMethodVelocityRadPerSec");
verifyEqual(testCase,string(cfg.outputs(4).name),"filteredMMethodVelocityRadPerSec");
end

function testRampUsesConfiguredLimitsAndReturnsToZero(testCase)
[cfg,~]=diagnostic_fixture();
ramp=build_ramp_profile(cfg,1,.5);
limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
verifyEqual(testCase,numel(ramp),5*cfg.mcu.sampleRateHz);
verifyEqual(testCase,double(max(ramp)),limits(2));
verifyEqual(testCase,double(min(ramp)),limits(1));
verifyEqual(testCase,ramp(1),cast(0,'like',ramp));
verifyEqual(testCase,ramp(end),cast(0,'like',ramp));
end

function testHeldEstimateReportsStaleZeroing(testCase)
[cfg,run]=diagnostic_fixture();
names=string({cfg.outputs.name});
run.y(:,names=="rawTMethodVelocityRadPerSec")=[1;1;1;0;0];
run.y(:,names=="standaloneTInvalidReason")=[0;0;0;2;2];
events=analyze_held_estimates(run,cfg,1);
verifyEqual(testCase,height(events),1);
verifyEqual(testCase,events.DurationSeconds,.2,'AbsTol',1e-12);
verifyEqual(testCase,events.EndReason,"stale pulse");
end

function testCountWordChangeEndsHeldEpisode(testCase)
[cfg,run]=diagnostic_fixture();
names=string({cfg.outputs.name});
run.y(:,names=="rawVelocityEstimateRadPerSec")=1;
run.y(4:5,names=="encoderCountWord3")=1;
events=analyze_held_estimates(run,cfg,2);
verifyEqual(testCase,events.EndReason,["encoder count changed";"capture ended"]);
verifyEqual(testCase,events.Run,[2;2]);
verifyEqual(testCase,events.DurationSeconds,[.2;.1],'AbsTol',1e-12);
end

function testZeroEstimatesDoNotCreateHeldEpisodes(testCase)
[cfg,run]=diagnostic_fixture();
events=analyze_held_estimates(run,cfg,1);
verifyEqual(testCase,height(events),0);
end

function testDiagnosticPlotsShareTimeAxes(testCase)
[cfg,run]=diagnostic_fixture();
previous=get(groot,'DefaultFigureVisible');
set(groot,'DefaultFigureVisible','off');
testCase.addTeardown(@() set(groot,'DefaultFigureVisible',previous));
plot_encoder_diagnostics(run,cfg,1);
fig=gcf;
testCase.addTeardown(@() close(fig));
axesHandles=findall(fig,'Type','axes');
verifyEqual(testCase,numel(axesHandles),6);
xlim(axesHandles(1),[.1 .3]);
for ax=axesHandles'
    verifyEqual(testCase,xlim(ax),[.1 .3]);
end
end

function [cfg,run]=diagnostic_fixture()
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants', ...
    'dc_motor_velocity_diagnostics','config.json'));
run=struct('t',(0:4)'*1e5,'u',zeros(5,1),'y',zeros(5,numel(cfg.outputs)));
end
