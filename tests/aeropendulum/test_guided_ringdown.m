function tests=test_guided_ringdown
tests=functiontests(localfunctions);
end

function testGuidedReleaseUsesMeasuredOnsetRatherThanCue(testCase)
[capture,raw,releaseTime]=fixture("normal",18.5);
[raw,phases]=replay(capture,raw);
result=capture.analyze(raw);
verifyTrue(testCase,result.Usable,result.Reason);
verifyEqual(testCase,unique(phases,'stable'),["Baseline","Position","Release","Decay","Complete"]);
time=signals.RunData.elapsed_time_seconds(raw.t);
verifyLessThan(testCase,time(result.CueIndex),releaseTime-capture.Plan.CycleSeconds/2);
verifyEqual(testCase,time(result.ReleaseIndex),releaseTime,'AbsTol',2/capture.Plan.SampleRateHz);
verifyGreaterThanOrEqual(testCase,result.PositivePeakCount,3);
verifyGreaterThanOrEqual(testCase,result.NegativePeakCount,2);
verifyLessThan(testCase,abs(result.InitialRateRadiansPerSecond),result.MaximumInitialRateRadiansPerSecond);
verifyEqual(testCase,unique(raw.u),capture.Plan.MotorOff);
end

function testBaselineNoiseAndDetectionDelayDoNotLookLikeAShove(testCase)
[capture,raw,~]=fixture("normal",18.5);
time=signals.RunData.elapsed_time_seconds(raw.t);
raw.y(:,1)=raw.y(:,1)+deg2rad(.05)*sin(2*pi*17*time);
raw=replay(capture,raw);
result=capture.analyze(raw);
verifyTrue(testCase,result.Usable,result.Reason);
verifyGreaterThan(testCase,capture.NoiseSigmaRadians,0);
end

function testDiagnosticChannelCannotChangeGuidanceOrAcceptance(testCase)
[capture,raw,~]=fixture("normal",18.5);
raw.y(:,2)=NaN;
raw=replay(capture,raw);
result=capture.analyze(raw);
verifyTrue(testCase,result.Usable,result.Reason);
end

function testMovingInsideBandDoesNotIssueCue(testCase)
[capture,raw,releaseTime]=fixture("normal",18.5);
time=signals.RunData.elapsed_time_seconds(raw.t);
positionStart=releaseTime-2*capture.Plan.CycleSeconds;
indices=time>=positionStart;
angle=deg2rad(capture.Plan.TargetDegrees)+.8*capture.Plan.BandRadians* ...
    sin(2*pi*4*(time(indices)-positionStart)/capture.Plan.CycleSeconds);
raw.y(indices,1)=1.6-angle;
replay(capture,raw);
verifyTrue(testCase,isnan(capture.CueIndex));
verifyFalse(testCase,capture.analyze(raw).Usable);
end

function testReleaseBeforeCueCannotBeAccepted(testCase)
[capture,raw,releaseTime]=fixture("normal",18.5);
time=signals.RunData.elapsed_time_seconds(raw.t);
start=releaseTime-2*capture.Plan.CycleSeconds;
indices=time>=start;
raw.y(indices,1)=1.6;
replay(capture,raw);
verifyTrue(testCase,isnan(capture.CueIndex));
verifyFalse(testCase,capture.analyze(raw).Usable);
end

function testUnexpectedMotorCommandStopsCapture(testCase)
[capture,raw,~]=fixture("normal",18.5);
raw=prefix(raw,20);
raw.u(end)=capture.Plan.MotorOff+1;
verifyTrue(testCase,capture.observe(raw));
verifyEqual(testCase,capture.Phase,"Rejected");
verifyTrue(testCase,contains(capture.Reason,"command echo"));
end

function testNonfiniteFilteredSampleStopsCapture(testCase)
[capture,raw,~]=fixture("normal",18.5);
raw=prefix(raw,20);raw.y(end,1)=NaN;
verifyTrue(testCase,capture.observe(raw));
verifyEqual(testCase,capture.Phase,"Rejected");
end

function testNonfiniteTimestampStopsCapture(testCase)
[capture,raw,~]=fixture("normal",18.5);
raw=prefix(raw,20);raw.t(end)=NaN;
verifyTrue(testCase,capture.observe(raw));
verifyEqual(testCase,capture.Phase,"Rejected");
end

function testOutwardMotionAfterCueStopsCapture(testCase)
[capture,raw,releaseTime]=fixture("normal",18.5);
time=signals.RunData.elapsed_time_seconds(raw.t);
indices=time>releaseTime;
raw.y(indices,1)=1.6-deg2rad(capture.Plan.TargetDegrees)-2*capture.Plan.BandRadians;
replay(capture,raw);
verifyEqual(testCase,capture.Phase,"Rejected");
verifyTrue(testCase,contains(capture.Reason,"Outward movement"));
end

function testManualReleaseCanExceedPoweredExperimentCeiling(testCase)
[capture,raw,~]=fixture("normal",90);
raw=replay(capture,raw);
verifyEqual(testCase,capture.Plan.TargetDegrees,90);
verifyEqual(testCase,capture.Phase,"Complete");
verifyTrue(testCase,isfinite(capture.ReleaseIndex));
verifyEqual(testCase,unique(raw.u),capture.Plan.MotorOff);
end

function testInwardShoveIsRejected(testCase)
[capture,raw,~]=fixture("shove",18.5);
raw=replay(capture,raw);
result=capture.analyze(raw);
verifyFalse(testCase,result.Usable);
verifyTrue(testCase,contains(result.Reason,"starting velocity"),result.Reason);
end

function testUnresolvedDecayIsRejected(testCase)
[capture,raw,~]=fixture("no oscillations",18.5);
raw=replay(capture,raw);
result=capture.analyze(raw);
verifyFalse(testCase,result.Usable);
verifyTrue(testCase,contains(result.Reason,"peaks"),result.Reason);
end

function testHangingReferenceShiftIsRejected(testCase)
[capture,raw,releaseTime]=fixture("normal",18.5);
time=signals.RunData.elapsed_time_seconds(raw.t);
offset=2*capture.Plan.BandRadians*min(1,max(0, ...
    (time-releaseTime-3*capture.Plan.CycleSeconds)/capture.Plan.CycleSeconds));
raw.y(:,1)=raw.y(:,1)-offset;
raw=replay(capture,raw);
result=capture.analyze(raw);
verifyFalse(testCase,result.Usable);
verifyTrue(testCase,contains(result.Reason,"hanging reference"),result.Reason);
end

function testCancellationRetainsAnUnusablePartialRecord(testCase)
[capture,raw,~]=fixture("normal",18.5);
raw=prefix(raw,20);capture.observe(raw);capture.cancel();
verifyTrue(testCase,capture.observe(raw));
result=capture.analyze(raw);
verifyFalse(testCase,result.Usable);
verifyEqual(testCase,result.Phase,"Cancelled");
end

function testUnstableBaselineTimesOut(testCase)
[capture,raw,~]=fixture("normal",18.5);
time=signals.RunData.elapsed_time_seconds(raw.t);
last=ceil(capture.Plan.MaximumSetupSeconds*capture.Plan.SampleRateHz)+1;
raw=prefix(raw,last);
raw.y(:,1)=1.6+2*capture.Plan.BandRadians*sin(2*pi*time(1:last)/capture.Plan.CycleSeconds);
verifyTrue(testCase,capture.observe(raw));
verifyEqual(testCase,capture.Phase,"Rejected");
verifyTrue(testCase,contains(capture.Reason,"Timed out"));
end

function [capture,raw,releaseTime]=fixture(mode,targetDegrees)
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz=100;
cfg.validation.movementDiscovery.maximumRestWaitSeconds=10;
dynamics=struct('NaturalFrequencyRadPerSecond',5,'DampingRatio',.14,'SettlingTime',6);
capture=AeropendulumRingdown(cfg,dynamics,targetDegrees);
cycle=capture.Plan.CycleSeconds;
baselineEnd=capture.BaselineSeconds+cycle/4;
rampEnd=baselineEnd+cycle;
% Round the actual release to a recorded sample; the user reacts after cueing.
releaseTime=round((rampEnd+2*cycle)*cfg.mcu.sampleRateHz)/cfg.mcu.sampleRateHz;
time=(0:1/cfg.mcu.sampleRateHz:releaseTime+capture.Plan.DecaySeconds+cycle)';
angle=deg2rad(capture.Plan.TargetDegrees)*min(1,max(0,(time-baselineEnd)/cycle));
free=find(time>=releaseTime);
speed=0;
if mode=="shove", speed=-1; end
[~,trajectory]=ode45(@(~,x) [x(2);-25*sin(x(1))-1.4*x(2)], ...
    time(free)-releaseTime,[deg2rad(capture.Plan.TargetDegrees);speed]);
angle(free)=trajectory(:,1);
if mode=="no oscillations"
    angle(free)=deg2rad(capture.Plan.TargetDegrees)*exp(-(time(free)-releaseTime)/cycle);
end
raw=struct('t',time*1e6,'u',repmat(capture.Plan.MotorOff,numel(time),1), ...
    'y',[1.6-angle,100*sin(20*time)]);
end

function [raw,phases]=replay(capture,raw)
step=max(1,round(capture.Plan.CycleSeconds*capture.Plan.SampleRateHz/20));
phases=capture.Phase;
last=0;
for count=step:step:numel(raw.t)
    last=count;
    stop=capture.observe(prefix(raw,count));
    phases(end+1)=capture.Phase; %#ok<AGROW>
    if stop, break; end
end
raw=prefix(raw,last);
end

function partial=prefix(raw,count)
partial=struct('t',raw.t(1:count),'u',raw.u(1:count,:), ...
    'y',raw.y(1:count,:));
end
