function tests=test_guided_ringdown
tests=functiontests(localfunctions);
end

function testSavedResultsIgnoreUnrelatedSettingsAndComments(testCase)
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
directory=folder.Folder;
trials=repmat(struct('Path',"saved trial",'Role',"training"),cfg.validation.ringdown.trialCount,1);
mechanics=struct('Accepted',true,'NormalizedRmseByTrial',zeros(numel(trials),1), ...
    'HeldOutTrials',numel(trials));
AeropendulumRingdown.save_results(cfg,trials,mechanics,directory);
cfg.validation.movementDiscovery.maximumRestWaitSeconds=30;
cfg.validation.ringdown.trialCountComment='Changed description';
cfg.measurementFilter.maximumPhaseLagDegrees=10;
[actualTrials,actualMechanics]=AeropendulumRingdown.run(cfg,struct(),directory, ...
    @(varargin) error('Test:UnexpectedAcquisition','Saved releases should be reused.'), ...
    @(varargin) error('Test:UnexpectedPrompt','Saved releases should be reused.'));
verifyEqual(testCase,actualTrials,trials);
verifyEqual(testCase,actualMechanics,mechanics);
end

function testPullAndReleaseUsesMeasuredTurningPointWithoutHold(testCase)
[capture,raw,releaseTime]=fixture("normal",18.5);
[raw,phases]=replay(capture,raw);
result=capture.analyze(raw);
verifyTrue(testCase,result.Usable,result.Reason);
verifyEqual(testCase,unique(phases,'stable'),["Baseline","Position","Decay","Complete"]);
time=signals.RunData.elapsed_time_seconds(raw.t);
verifyGreaterThan(testCase,result.FitStartIndex,result.ReleaseIndex);
verifyGreaterThanOrEqual(testCase,result.FitStartIndex,result.InwardIndex);
verifyGreaterThanOrEqual(testCase,time(result.FitStartIndex)-time(result.ReleaseIndex), ...
    capture.Plan.CycleSeconds/8-1/capture.Plan.SampleRateHz);
verifyEqual(testCase,time(result.ReleaseIndex),releaseTime,'AbsTol',2/capture.Plan.SampleRateHz);
verifyGreaterThanOrEqual(testCase,result.PositivePeakCount,3);
verifyGreaterThanOrEqual(testCase,result.NegativePeakCount,2);
verifyEqual(testCase,unique(raw.u),capture.Plan.MotorOff);
end

function testEveryReleaseObservesItsOwnDirection(testCase)
for direction=[-1 1]
    [capture,raw,~]=fixture("normal",18.5);
    raw.y(:,1)=1.6+direction*(1.6-raw.y(:,1));
    raw=replay(capture,raw);
    result=capture.analyze(raw);
    verifyTrue(testCase,result.Usable,result.Reason);
    verifyEqual(testCase,result.OutputDirection,direction);
    dynamics=capture.discover_dynamics(raw);
    verifyEqual(testCase,dynamics.NaturalFrequencyRadPerSecond,5,'RelTol',.03);
end
end

function testSlowRetreatAfterMaximumIsExcludedFromFit(testCase)
[capture,raw,releaseTime]=fixture("normal",85);
time=signals.RunData.elapsed_time_seconds(raw.t);
first=find(time>=releaseTime,1);
% Pause near the measured maximum before the actual inward swing.
count=round(capture.Plan.CycleSeconds*capture.Plan.SampleRateHz);
held=linspace(raw.y(first,1),raw.y(first,1)+capture.Plan.BandRadians,count)';
raw.y=[raw.y(1:first-1,:);[held,zeros(count,1)];raw.y(first:end,:)];
raw.u=repmat(capture.Plan.MotorOff,size(raw.y,1),1);
raw.t=(0:size(raw.y,1)-1)'/capture.Plan.SampleRateHz*1e6;
raw=replay(capture,raw);
result=capture.analyze(raw);
verifyTrue(testCase,result.Usable,result.Reason);
verifyGreaterThanOrEqual(testCase,result.FitStartIndex,first+count);
verifyGreaterThanOrEqual(testCase,result.FitStartIndex,result.InwardIndex);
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

function testOutwardPullDoesNotStartDecay(testCase)
[capture,raw,releaseTime]=fixture("normal",85);
time=signals.RunData.elapsed_time_seconds(raw.t);
raw=prefix(raw,find(time<releaseTime,1,'last'));
replay(capture,raw);
verifyEqual(testCase,capture.Phase,"Position");
verifyTrue(testCase,isnan(capture.ReleaseIndex));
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

function testManualReleaseCanExceedPoweredExperimentCeiling(testCase)
[capture,raw,~]=fixture("normal",90);
raw=replay(capture,raw);
verifyGreaterThan(testCase,max(rad2deg(1.6-raw.y(:,1))),89);
result=capture.analyze(raw);
verifyTrue(testCase,result.Usable,result.Reason);
verifyEqual(testCase,capture.Phase,"Complete");
verifyTrue(testCase,isfinite(capture.ReleaseIndex));
verifyEqual(testCase,unique(raw.u),capture.Plan.MotorOff);
end

function testReleaseFromOppositeSideNeedsNoTarget(testCase)
[capture,raw,~]=fixture("normal",-85);
raw=replay(capture,raw);
verifyEqual(testCase,capture.Phase,"Complete");
verifyTrue(testCase,isfinite(capture.ReleaseIndex));
verifyEqual(testCase,unique(raw.u),capture.Plan.MotorOff);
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

function testFirstReleaseDiscoversTimingWithoutPoweredDynamics(testCase)
[~,raw,~]=fixture("normal",18.5);
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz=100;
timing=struct('CycleSeconds',cfg.validation.ringdown.discoveryWindowSeconds, ...
    'DecaySeconds',cfg.validation.movementDiscovery.maximumRestWaitSeconds);
capture=AeropendulumRingdown(cfg,timing);
replay(capture,raw);
verifyEqual(testCase,capture.Phase,"Complete");
dynamics=capture.discover_dynamics(raw);
verifyEqual(testCase,dynamics.NaturalFrequencyRadPerSecond,5,'RelTol',.03);
verifyEqual(testCase,dynamics.DampingRatio,.14,'RelTol',.1);
later=AeropendulumRingdown.timing(cfg,dynamics);
verifyGreaterThan(testCase,later.DecaySeconds,later.CycleSeconds);
end

function testMeasuredRestFinishesBeforeDiscoveryTimeout(testCase)
[~,raw,~]=fixture("normal",18.5);
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz=100;
capture=AeropendulumRingdown(cfg,struct('CycleSeconds',cfg.validation.ringdown.discoveryWindowSeconds, ...
    'DecaySeconds',cfg.validation.movementDiscovery.maximumRestWaitSeconds));
raw=replay(capture,raw);
verifyEqual(testCase,capture.Phase,"Complete");
t=signals.RunData.elapsed_time_seconds(raw.t);
verifyLessThan(testCase,t(end)-t(capture.ReleaseIndex),capture.Plan.DecaySeconds/2);
result=capture.analyze(raw);
verifyTrue(testCase,result.Usable,result.Reason);
tail=raw.y(t>=t(end)-AeropendulumBaselineGuard.ObservationSeconds,1);
verifyLessThanOrEqual(testCase,diff(prctile(tail,[5 95])),capture.Plan.BandRadians);
end

function testFirstHangingCrossingDoesNotFinishCapture(testCase)
[capture,raw,releaseTime]=fixture("normal",85);
t=signals.RunData.elapsed_time_seconds(raw.t);
last=find(t>=releaseTime+capture.Plan.CycleSeconds/4,1);
replay(capture,prefix(raw,last));
verifyEqual(testCase,capture.Phase,"Decay");
end

function testDiscoveryRequiresObservedOscillations(testCase)
[capture,raw,~]=fixture("normal",18.5);
replay(capture,raw);
raw.y(:,1)=1.6;
verifyError(testCase,@() capture.discover_dynamics(raw),'Ringdown:UnresolvedDiscovery');
end

function [capture,raw,releaseTime]=fixture(mode,releaseDegrees)
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz=100;
cfg.validation.movementDiscovery.maximumRestWaitSeconds=10;
dynamics=struct('NaturalFrequencyRadPerSecond',5,'DampingRatio',.14,'SettlingTime',6);
capture=AeropendulumRingdown(cfg,AeropendulumRingdown.timing(cfg,dynamics));
cycle=capture.Plan.CycleSeconds;
baselineEnd=AeropendulumBaselineGuard.ObservationSeconds+cycle/4;
rampEnd=baselineEnd+cycle;
% Release immediately after lifting: no stationary hold or cue.
releaseTime=round(rampEnd*cfg.mcu.sampleRateHz)/cfg.mcu.sampleRateHz;
time=(0:1/cfg.mcu.sampleRateHz:releaseTime+capture.Plan.DecaySeconds+cycle)';
angle=deg2rad(releaseDegrees)*min(1,max(0,(time-baselineEnd)/cycle));
free=find(time>=releaseTime);
[~,trajectory]=ode45(@(~,x) [x(2);-25*sin(x(1))-1.4*x(2)], ...
    time(free)-releaseTime,[deg2rad(releaseDegrees);0]);
angle(free)=trajectory(:,1);
if mode=="no oscillations"
    angle(free)=deg2rad(releaseDegrees)*exp(-(time(free)-releaseTime)/cycle);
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
