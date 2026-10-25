function tests = test_filter_design
tests = functiontests(localfunctions);
end

function testCleanSignalNeedsNoFilter(testCase)
[cfg, dynamics, noise] = fixture(50, .001, 50);
verifyTrue(testCase, noise.SignalIsClean);
result = AeropendulumFilterDesign(cfg, dynamics, noise).run();

verifyEqual(testCase, result.Status, "NotRequired");
verifyEmpty(testCase, result.SecondOrderSections);
verifyFalse(testCase, result.RequiresFirmwareValidation);
end

function testHighFrequencyNoiseCanBeFilteredWithoutStartupOrBandDistortion(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
verifyFalse(testCase, noise.Checks.NoiseAmplitudeClean);
verifyTrue(testCase, noise.Checks.InBandNoiseClean);
result = AeropendulumFilterDesign(cfg, dynamics, noise).run();

verifyEqual(testCase, result.Status, "ReadyForDeployment");
verifyClass(testCase, result.SecondOrderSections, 'single');
verifyEqual(testCase, size(result.SecondOrderSections, 2), 6);
verifyTrue(testCase, result.Assessment.SignalIsClean);
verifyTrue(testCase, result.RequiresFirmwareValidation);
verifyEqual(testCase, result.ProtectedBandUpperHz, 6);
verifyLessThanOrEqual(testCase, abs(result.GainErrorDb), ...
    cfg.measurementFilter.maximumPassbandLossDb);
verifyLessThanOrEqual(testCase, result.PhaseLagDegrees, ...
    cfg.measurementFilter.maximumPhaseLagDegrees);
verifyEqual(testCase, height(result.ClampedSummary), 3);
verifyTrue(testCase, result.ClampedMeasured);
verifyTrue(testCase, all(result.ClampedSummary.Passed));
constantPitch = 1.6*ones(100, 1);
filtered = AeropendulumFilterDesign.apply_filter( ...
    result.SecondOrderSections, constantPitch);
verifyEqual(testCase, double(filtered), constantPitch, 'AbsTol', 2e-6);
folder = string(tempname);
mkdir(folder);
testCase.addTeardown(@() rmdir(folder, 's'));
headerPath = MeasurementFilterCodeWriter.write( ...
    folder, double(result.SecondOrderSections), cfg.mcu.sampleRateHz);
verifyTrue(testCase, isfile(headerPath));
end

function testFreeOnlyHighFrequencyDesignDoesNotClaimClampedEvidence(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
noise = without_clamped(noise, cfg);
result = AeropendulumFilterDesign(cfg, dynamics, noise).run();

verifyEqual(testCase, result.Status, "ReadyForDeployment");
verifyTrue(testCase, result.Assessment.SignalIsClean);
verifyTrue(testCase, result.RequiresFirmwareValidation);
verifyFalse(testCase, result.ClampedMeasured);
verifyEmpty(testCase, result.RawAssessment.Clamped);
verifyEmpty(testCase, result.Assessment.Clamped);
verifyEmpty(testCase, result.ClampedSummary);
verifyTrue(testCase, all(isnan(result.Candidates.ClampedClean)));
verifyTrue(testCase, contains(result.Reason, "recorded free-step range"));
verifyTrue(testCase, contains(result.Reason, "clamped vibration was not measured"));
end

function testFreeOnlyCleanSignalReportsItsMeasurementScope(testCase)
[cfg, dynamics, noise] = fixture(50, .001, 50);
noise = without_clamped(noise, cfg);
result = AeropendulumFilterDesign(cfg, dynamics, noise).run();

verifyEqual(testCase, result.Status, "NotRequired");
verifyFalse(testCase, result.ClampedMeasured);
verifyFalse(testCase, result.RequiresFirmwareValidation);
verifyTrue(testCase, contains(result.Reason, "recorded free-step range"));
end

function testFreeOnlyInBandMotionStillRejectsFiltering(testCase)
[cfg, dynamics, noise] = fixture(1, .02, 1);
noise = without_clamped(noise, cfg);
result = AeropendulumFilterDesign(cfg, dynamics, noise).run();

verifyEqual(testCase, result.Status, "Rejected");
verifyFalse(testCase, result.ClampedMeasured);
verifyEmpty(testCase, result.SecondOrderSections);
verifyFalse(testCase, result.RequiresFirmwareValidation);
end

function testDesignReplaysRawDiagnosticInsteadOfCurrentPrimaryFilter(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 20);
verifyFalse(testCase, noise.SignalIsClean);
verifyTrue(testCase, noise.Checks.InBandNoiseClean);
result = AeropendulumFilterDesign(cfg, dynamics, noise).run();

verifyEqual(testCase, result.Status, "ReadyForDeployment");
verifyTrue(testCase, result.Assessment.SignalIsClean);
replayed = AeropendulumFilterDesign.apply_filter( ...
    result.SecondOrderSections, noise.FreeCapture.RawRun.y(:, 2));
assessment = step_assessment(cfg, dynamics, double(replayed));
verifyTrue(testCase, assessment.SignalIsClean);
end

function testDesignReplaysSeparateFreeCaptureInsteadOfIdentificationStep(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 20);
% The fitted identification capture can be shorter and lack a raw diagnostic.
% The independently acquired free capture is the evidence used for design.
dynamics.TimeSeconds = dynamics.TimeSeconds(1:10);
dynamics.RawRun = struct('t', dynamics.RawRun.t(1:10), ...
    'u', dynamics.RawRun.u(1:10), 'y', dynamics.RawRun.y(1:10, 1));
result = AeropendulumFilterDesign(cfg, dynamics, noise).run();

verifyEqual(testCase, result.Status, "ReadyForDeployment");
verifyTrue(testCase, result.Assessment.SignalIsClean);
capture = noise.FreeCapture;
replayed = AeropendulumFilterDesign.apply_filter( ...
    result.SecondOrderSections, capture.RawRun.y(:, 2));
time = signals.RunData.elapsed_time_seconds(capture.RawRun.t);
expected = NoiseProfileAnalysis.analyze_window( ...
    time(capture.SettledIndices), double(replayed(capture.SettledIndices)), ...
    cfg.mcu.sampleRateHz, dynamics.BandwidthUpperConfidenceHz);
verifyEqual(testCase, result.Assessment.Free.Mean, expected.Mean, 'AbsTol', 1e-12);
verifyEqual(testCase, result.Assessment.Free.RmsNoise, expected.RmsNoise, 'AbsTol', 1e-12);
verifyEqual(testCase, numel(result.Assessment.Free.Residual), numel(capture.SettledIndices));
end

function testMissingOrInvalidEvidenceCannotProduceDeployableFilter(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
missingFree = noise;
missingFree.Free = [];
shortDynamics = dynamics;
keep = dynamics.TimeSeconds < dynamics.StepStartTime+dynamics.SettlingTime+.1;
shortDynamics.TimeSeconds = dynamics.TimeSeconds(keep);
shortDynamics.RawRun = struct('t', dynamics.RawRun.t(keep), ...
    'u', dynamics.RawRun.u(keep), 'y', dynamics.RawRun.y(keep, :));
[assessment, off, free, shortCapture] = step_assessment( ...
    cfg, shortDynamics, shortDynamics.RawRun.y(:, 1));
unresolved = noise;
unresolved.FreeCapture = shortCapture;
unresolved.Off = off;
unresolved.Free = free;
unresolved.Metrics = assessment.Metrics;
unresolved.Checks = assessment.Checks;
unresolved.SignalIsClean = assessment.SignalIsClean;
verifyFalse(testCase, unresolved.Checks.SpectralBandResolved);
nonfinite = noise;
nonfinite.FreeCapture.RawRun.y(end, 2) = NaN;
cases = {dynamics, missingFree; shortDynamics, unresolved; dynamics, nonfinite};
for index = 1:size(cases, 1)
    result = AeropendulumFilterDesign(cfg, cases{index, 1}, cases{index, 2}).run();
    verifyEqual(testCase, result.Status, "Rejected");
    verifyEmpty(testCase, result.SecondOrderSections);
    verifyFalse(testCase, result.RequiresFirmwareValidation);
end
end

function testInBandMotionIsNotFlattenedToPassNoiseGate(testCase)
[cfg, dynamics, noise] = fixture(1, .02, 1);
verifyFalse(testCase, noise.Checks.InBandNoiseClean);
result = AeropendulumFilterDesign(cfg, dynamics, noise).run();

verifyEqual(testCase, result.Status, "Rejected");
verifyEmpty(testCase, result.SecondOrderSections);
end

function testNoiseNearProtectedBandCannotMeetNoiseAndDistortionLimits(testCase)
[cfg, dynamics, noise] = fixture(8, .06, 8);
verifyTrue(testCase, noise.Checks.InBandNoiseClean);
result = AeropendulumFilterDesign(cfg, dynamics, noise).run();

verifyEqual(testCase, result.Status, "Rejected");
verifyEmpty(testCase, result.SecondOrderSections);
end

function testPhaseBudgetCanPreventOtherwiseUsefulFilter(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
cfg.measurementFilter.maximumPhaseLagDegrees = 1;
result = AeropendulumFilterDesign(cfg, dynamics, noise).run();

verifyEqual(testCase, result.Status, "Rejected");
verifyEmpty(testCase, result.SecondOrderSections);
end

function testEveryClampedHoldMustPassAfterReplay(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
indices = noise.Profile.SegmentStartIndices(2):noise.Profile.SegmentEndIndices(2);
time = signals.RunData.elapsed_time_seconds(noise.RawRun.t);
noise.RawRun.y(indices, 2) = noise.RawRun.y(indices, 2) + .03*sin(2*pi*time(indices));
verifyTrue(testCase, noise.Checks.InBandNoiseClean);
result = AeropendulumFilterDesign(cfg, dynamics, noise).run();

verifyEqual(testCase, result.Status, "Rejected");
verifyTrue(testCase, result.ClampedMeasured);
verifyEmpty(testCase, result.SecondOrderSections);
end

function noise = without_clamped(noise, cfg)
noise.Clamped = struct([]);
noise.Profile = struct();
noise.RawRun = struct('t', [], 'u', [], 'y', zeros(0, numel(cfg.outputs)));
noise.ClampedMeasured = false;
end

function [cfg, dynamics, noise] = fixture(rawFrequencyHz, noiseAmplitude, primaryFrequencyHz)
root = fileparts(which('setup_sys_id_paths'));
cfg = config.ProjectConfig.build_cfg(fullfile(root, ...
    'sys_id', 'plants', 'aeropendulum', 'config.json'));
fs = cfg.mcu.sampleRateHz;
time = (0:15*fs-1).' / fs;
active = time >= 3;
basePitch = 1.6 - .5*(1-exp(-max(time-3, 0)/.3));
primary = basePitch + .0001*sin(2*pi*17*time) + ...
    active.*noiseAmplitude.*sin(2*pi*primaryFrequencyHz*time);
raw = basePitch + .0001*sin(2*pi*17*time) + ...
    active.*noiseAmplitude.*sin(2*pi*rawFrequencyHz*time);
dynamics = struct('RawRun', make_run(time, 1000+133*active, primary, raw), ...
    'TimeSeconds', time, 'StepStartTime', 3, 'SettlingTime', 2, ...
    'StepCommand', 1133, 'BaselineCommand', 1000, ...
    'BandwidthHz', 1.5, 'BandwidthUpperConfidenceHz', 2);
[assessment, off, free, freeCapture] = step_assessment(cfg, dynamics, primary);

levels = [1000; 1100; 1200];
holdCount = 5*fs;
windowCount = 3*fs;
input = [repelem(levels, holdCount); 1000*ones(fs, 1)];
clampedTime = (0:numel(input)-1).' / fs;
amplitude = [repelem([.0001; noiseAmplitude*.7; noiseAmplitude], holdCount); ...
    .0001*ones(fs, 1)];
basePitch = .8 + .00005*(input-1000);
primary = basePitch + amplitude.*sin(2*pi*primaryFrequencyHz*clampedTime);
raw = basePitch + amplitude.*sin(2*pi*rawFrequencyHz*clampedTime);
profile = struct('InputVector', uint16(input), 'InputLevels', levels, ...
    'HoldSampleCount', holdCount, 'SettlingSampleCount', 2*fs, ...
    'WindowSampleCount', windowCount, ...
    'SegmentStartIndices', (0:2).'*holdCount+1, ...
    'SegmentEndIndices', (1:3).'*holdCount);
windows = cell(3, 1);
for index = 1:3
    last = profile.SegmentEndIndices(index);
    indices = last-windowCount+1:last;
    window = NoiseProfileAnalysis.analyze_window( ...
        clampedTime(indices), primary(indices), fs, 2);
    window.CommandUs = levels(index);
    window.MeanPitchShiftRadians = window.Mean-.8;
    windows{index} = window;
end
noise = struct('Off', off, 'Free', free, 'FreeCapture', freeCapture, ...
    'Clamped', vertcat(windows{:}), ...
    'Profile', profile, 'RawRun', make_run(clampedTime, input, primary, raw), ...
    'Metrics', assessment.Metrics, 'Checks', assessment.Checks, ...
    'SignalIsClean', assessment.SignalIsClean);
end

function [assessment, off, free, capture] = step_assessment(cfg, dynamics, pitch)
time = dynamics.TimeSeconds;
baseline = time < dynamics.StepStartTime;
settled = time >= dynamics.StepStartTime+dynamics.SettlingTime;
capture = struct('RawRun', dynamics.RawRun, ...
    'BaselineIndices', find(baseline), 'SettledIndices', find(settled));
bandHz = max(dynamics.BandwidthHz, dynamics.BandwidthUpperConfidenceHz);
off = NoiseProfileAnalysis.analyze_window( ...
    time(baseline), pitch(baseline), cfg.mcu.sampleRateHz, bandHz);
free = NoiseProfileAnalysis.analyze_window( ...
    time(settled), pitch(settled), cfg.mcu.sampleRateHz, bandHz);
assessment = NoiseProfileAnalysis.assess_signal(cfg, pitch, [off; free], free.Spectrum);
end

function rawRun = make_run(time, input, primary, raw)
rawRun = struct('t', time*1e6, 'u', double(input), 'y', [primary, raw]);
end
