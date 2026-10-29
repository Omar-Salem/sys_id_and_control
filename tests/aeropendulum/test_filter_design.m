function tests = test_filter_design
tests = functiontests(localfunctions);
end

function testCleanSignalNeedsNoFilter(testCase)
[cfg, dynamics, noise] = fixture(50, .001, 50);
verifyTrue(testCase, noise.SignalIsClean);
result = design_filter(cfg, dynamics, noise);

verifyEqual(testCase, result.Status, "NotRequired");
verifyEmpty(testCase, result.SecondOrderSections);
verifyFalse(testCase, result.RequiresFirmwareValidation);
end

function testHighFrequencyNoiseCanBeFilteredWithoutStartupOrBandDistortion(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
verifyFalse(testCase, noise.Checks.NoiseAmplitudeClean);
verifyTrue(testCase, noise.Checks.InBandNoiseClean);
result = design_filter(cfg, dynamics, noise);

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
constantPitch = 1.6*ones(100, 1);
filtered = measurement_filtering.MeasurementFilterDesigner.apply_filter( ...
    result.SecondOrderSections, constantPitch);
verifyEqual(testCase, double(filtered), constantPitch, 'AbsTol', 2e-6);
folder = string(tempname);
mkdir(folder);
testCase.addTeardown(@() rmdir(folder, 's'));
headerPath = measurement_filtering.MeasurementFilterCodeWriter.write( ...
    folder, double(result.SecondOrderSections), cfg.mcu.sampleRateHz);
verifyTrue(testCase, isfile(headerPath));
end

function testCleanSignalReportsItsMeasurementScope(testCase)
[cfg, dynamics, noise] = fixture(50, .001, 50);
result = design_filter(cfg, dynamics, noise);

verifyEqual(testCase, result.Status, "NotRequired");
verifyFalse(testCase, result.RequiresFirmwareValidation);
verifyTrue(testCase, contains(result.Reason, "recorded free-step range"));
end

function testInBandMotionRejectsFiltering(testCase)
[cfg, dynamics, noise] = fixture(1, .02, 1);
result = design_filter(cfg, dynamics, noise);

verifyEqual(testCase, result.Status, "Rejected");
verifyEmpty(testCase, result.SecondOrderSections);
verifyFalse(testCase, result.RequiresFirmwareValidation);
end

function testDesignReplaysRawDiagnosticInsteadOfCurrentPrimaryFilter(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 20);
verifyFalse(testCase, noise.SignalIsClean);
verifyTrue(testCase, noise.Checks.InBandNoiseClean);
result = design_filter(cfg, dynamics, noise);

verifyEqual(testCase, result.Status, "ReadyForDeployment");
verifyTrue(testCase, result.Assessment.SignalIsClean);
replayed = measurement_filtering.MeasurementFilterDesigner.apply_filter( ...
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
result = design_filter(cfg, dynamics, noise);

verifyEqual(testCase, result.Status, "ReadyForDeployment");
verifyTrue(testCase, result.Assessment.SignalIsClean);
capture = noise.FreeCapture;
replayed = measurement_filtering.MeasurementFilterDesigner.apply_filter( ...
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
missingFree.FreeCapture.SettledIndices = zeros(0, 1);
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
    result = design_filter(cfg, cases{index, 1}, cases{index, 2});
    verifyEqual(testCase, result.Status, "Rejected");
    verifyEmpty(testCase, result.SecondOrderSections);
    verifyFalse(testCase, result.RequiresFirmwareValidation);
end
end

function testInBandMotionIsNotFlattenedToPassNoiseGate(testCase)
[cfg, dynamics, noise] = fixture(1, .02, 1);
verifyFalse(testCase, noise.Checks.InBandNoiseClean);
result = design_filter(cfg, dynamics, noise);

verifyEqual(testCase, result.Status, "Rejected");
verifyEmpty(testCase, result.SecondOrderSections);
end

function testNoiseNearProtectedBandCannotMeetNoiseAndDistortionLimits(testCase)
[cfg, dynamics, noise] = fixture(8, .06, 8);
cfg.measurementFilter.notchMaximumPeakCount = 0;
verifyTrue(testCase, noise.Checks.InBandNoiseClean);
result = design_filter(cfg, dynamics, noise);

verifyEqual(testCase, result.Status, "Rejected");
verifyEmpty(testCase, result.SecondOrderSections);
end

function testNotchCanMeetPhaseBudgetThatRejectsLowPass(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
cfg.measurementFilter.maximumPhaseLagDegrees = 1;
result = design_filter(cfg, dynamics, noise);
verifyEqual(testCase, result.Status, "ReadyForDeployment");
verifyEqual(testCase, result.Family, "Butterworth notch");
verifyLessThanOrEqual(testCase, result.PhaseLagDegrees, 1);
verifyFalse(testCase, any(result.Candidates.Accepted(result.Candidates.Family == "Butterworth LPF")));
cfg.measurementFilter.notchMaximumPeakCount = 0;
lowPassOnly = design_filter(cfg, dynamics, noise);
verifyEqual(testCase, lowPassOnly.Status, "Rejected");
verifyEmpty(testCase, lowPassOnly.SecondOrderSections);
end

function testSearchEvaluatesEveryCandidateAndSelectsLargestNoiseReserve(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
result = design_filter(cfg, dynamics, noise);
verifyEqual(testCase, result.Status, "ReadyForDeployment");
verifyEqual(testCase, nnz(result.Candidates.Family == "Butterworth LPF"), ...
    numel(unique(cfg.measurementFilter.lowPassButterworthOrders))*cfg.measurementFilter.cutoffCandidateCount);
accepted = result.Candidates(result.Candidates.Accepted == 1, :);
verifyGreaterThan(testCase, height(accepted), 1);
verifyEqual(testCase, result.NoiseHeadroomFraction, max(accepted.NoiseHeadroomFraction), 'AbsTol', 1e-12);
verifyGreaterThanOrEqual(testCase, result.NoiseHeadroomFraction, cfg.measurementFilter.minimumNoiseHeadroomFraction);
verifyLessThanOrEqual(testCase, result.WorstRmsNoiseRatio, ...
    (1-cfg.measurementFilter.minimumNoiseHeadroomFraction)*cfg.validation.noiseProfile.maximumRmsNoiseToResponseSpanRatio);
end

function testBareReplayPassCannotBypassRequiredReserve(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
cfg.measurementFilter.minimumNoiseHeadroomFraction = .999999;
result = design_filter(cfg, dynamics, noise);
verifyEqual(testCase, result.Status, "Rejected");
verifyTrue(testCase, any(result.Candidates.SignalClean == 1));
verifyFalse(testCase, any(result.Candidates.Accepted == 1));
verifyFalse(testCase, result.RequiresFirmwareValidation);
verifyEmpty(testCase, result.SecondOrderSections);
end

function testEarlyWindowNoiseCannotBeHiddenByQuietLaterWindows(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
indices = noise.FreeCapture.SettledIndices;
first = indices(1:floor(numel(indices)/3));
time = signals.RunData.elapsed_time_seconds(noise.FreeCapture.RawRun.t);
noise.FreeCapture.RawRun.y(first, 2) = noise.FreeCapture.RawRun.y(first, 2) + .011*sin(2*pi*time(first));
result = design_filter(cfg, dynamics, noise);
verifyTrue(testCase, result.RawAssessment.Checks.InBandNoiseClean);
verifyEqual(testCase, result.Status, "Rejected");
verifyFalse(testCase, result.RequiresFirmwareValidation);
verifyEmpty(testCase, result.SecondOrderSections);
end

function testCandidateReportDistinguishesFailedAndUnevaluatedChecks(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
result = design_filter(cfg, dynamics, noise);
rows = result.Candidates;
verifyEqual(testCase, rows.GainMarginDb, cfg.measurementFilter.maximumPassbandLossDb-rows.GainErrorDb);
verifyEqual(testCase, rows.PhaseMarginDegrees, cfg.measurementFilter.maximumPhaseLagDegrees-rows.PhaseLagDegrees);
evaluated = rows.ReplayEvaluated;
verifyTrue(testCase, any(~evaluated));
verifyTrue(testCase, all(isnan(rows.NoiseHeadroomFraction(~evaluated))));
verifyTrue(testCase, all(contains(rows.FailedConditions(~evaluated), "replay not evaluated")));
verifyTrue(testCase, all(strlength(rows.FailedConditions(rows.Accepted == 1)) == 0));
verifyEqual(testCase, rows.RmsHeadroomPercent(evaluated), ...
    100*(1-rows.WorstRmsNoiseRatio(evaluated)/cfg.validation.noiseProfile.maximumRmsNoiseToResponseSpanRatio));
verifyEqual(testCase, rows.ReserveMarginPercentagePoints(evaluated), ...
    100*(rows.NoiseHeadroomFraction(evaluated)-cfg.measurementFilter.minimumNoiseHeadroomFraction));
report = evalc('measurement_filtering.MeasurementFilterDesignReport.print(result, cfg.measurementFilter, cfg.validation.noiseProfile);');
verifySubstring(testCase, report, 'NOT EVALUATED');
verifySubstring(testCase, report, 'FailedConditions');
verifySubstring(testCase, report, 'ReserveMarginPercentagePoints');
end

function testSpectrumGuidedNotchesAndCascadesAreEvaluatedAndCodegenCompatible(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
result = design_filter(cfg, dynamics, noise);
rows = result.Candidates;
verifyTrue(testCase, any(rows.Family == "Butterworth notch"));
verifyTrue(testCase, any(rows.Family == "Notch + Butterworth LPF"));
notches = rows(rows.Family == "Butterworth notch", :);
verifyTrue(testCase, any(abs(notches.NotchCenterHz-50) < .2));
verifyGreaterThan(testCase, notches.NotchCenterHz-notches.NotchBandwidthHz/2, result.ProtectedBandUpperHz);
verifyTrue(testCase, any(notches.Accepted == 1));
verifyEqual(testCase, result.Status, "ReadyForDeployment");
folder = string(tempname);
mkdir(folder);
testCase.addTeardown(@() rmdir(folder, 's'));
header = measurement_filtering.MeasurementFilterCodeWriter.write(folder, double(result.SecondOrderSections), cfg.mcu.sampleRateHz);
verifyTrue(testCase, isfile(header));
end

function testInBandPeaksNeverBecomeNotchCandidates(testCase)
[cfg, dynamics, noise] = fixture(1, .02, 1);
spectrum = noise.Free.Spectrum;
candidates = measurement_filtering.MeasurementFilterCandidates.build(cfg.measurementFilter, cfg.mcu.sampleRateHz, ...
    3*dynamics.BandwidthUpperConfidenceHz, spectrum);
centers = [candidates.NotchCenterHz];
verifyTrue(testCase, all(isnan(centers) | centers > 3*dynamics.BandwidthUpperConfidenceHz));
end

function testFirCandidatesUseMeasuredResponseAndPreserveOddOrder(testCase)
[cfg, dynamics, noise] = fixture(50, .06, 50);
result = design_filter(cfg, dynamics, noise);
fir = result.Candidates(result.Candidates.Family == "Windowed FIR LPF", :);
verifyEqual(testCase, height(fir), numel(unique(cfg.measurementFilter.lowPassFirOrders))*cfg.measurementFilter.cutoffCandidateCount);
verifyTrue(testCase, any(fir.Order == 7));
verifyTrue(testCase, any(isfinite(fir.AchievedCutoffHz)));
expectedPhase = 360*result.ProtectedBandUpperHz*(fir.Order/2)/cfg.mcu.sampleRateHz;
verifyEqual(testCase, fir.PhaseLagDegrees, expectedPhase, 'AbsTol', .05);
% A short order-7 FIR need not achieve its requested low cutoff.
short = fir(fir.Order == 7, :);
[~, index] = min(short.CutoffHz);
verifyGreaterThan(testCase, short.AchievedCutoffHz(index), short.CutoffHz(index));
verifyTrue(testCase, all(fir.PhaseLagDegrees(fir.Accepted == 1) <= cfg.measurementFilter.maximumPhaseLagDegrees));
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

noise = struct('Off', off, 'Free', free, 'FreeCapture', freeCapture, ...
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

function result = design_filter(cfg, dynamics, noise)
requirements = struct('SampleRateHz', cfg.mcu.sampleRateHz, ...
    'ProtectedBandUpperHz', 3*max([dynamics.BandwidthHz dynamics.BandwidthUpperConfidenceHz]), ...
    'NoiseLimits', cfg.validation.noiseProfile);
policy = measurement_filtering.RecordedStepFilterDesignPolicy(cfg,dynamics,noise,find(string({cfg.outputs.name})=="rawPitchAngle",1));
result = measurement_filtering.MeasurementFilterDesigner(cfg.measurementFilter, requirements, policy).run();
end
