function tests = VelocityEstimatorComparisonTest
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root=fileparts(which('setup_sys_id_paths'));
source=fileread(fullfile(root,'sys_id','plants','dc_motor','open_loop','scripts', ...
    'run_dc_motor_velocity_estimator_comparison.m'));
folder=tempname;
mkdir(folder);
testCase.addTeardown(@() rmdir(folder,'s'));
addpath(folder);
testCase.addTeardown(@() rmpath(folder));
% Exercise script-local functions without executing its hardware acquisition.
starts=regexp(source,'(?m)^function ','start');
names=["calculate_run_metrics","observable_direction","find_sustained_crossing", ...
    "robust_sigma","median_or_nan","percentile_or_nan","output_span","build_run_summary"];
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
verifySize(testCase,summary,[1 17]);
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
