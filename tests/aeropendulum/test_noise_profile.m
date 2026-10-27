function tests = test_noise_profile
tests = functiontests(localfunctions);
end

function testReusesFreeCaptureWithoutAcquisition(testCase)
[cfg, protocol, dynamics] = fixture();
analysis = AeropendulumNoiseProfileAnalysis(cfg, protocol, dynamics, ...
    @(~, ~, ~, ~) error('Test:UnexpectedAcquisition', 'No new capture is needed.'));
capture = analysis.prepare_free_capture();
result = analysis.run(capture);

verifyEqual(testCase, capture.RawRun, dynamics.RawRun);
verifyEqual(testCase, result.FreeCapture, capture);
verifyEqual(testCase, result.Summary.Condition, ["Motor off"; "Free step"]);
verifyTrue(testCase, result.SignalIsClean);
NoiseProfileAnalysis.require_clean_signal(result);

replay = AeropendulumNoiseProfileAnalysis.analyze_captures( ...
    cfg, dynamics, result.FreeCapture);
verifyEqual(testCase, replay.Metrics, result.Metrics);
verifyEqual(testCase, replay.Checks, result.Checks);
end

function testRejectsNoisyFreeSignal(testCase)
[cfg, protocol, dynamics] = fixture();
cases = [.025 17; .006 1.5];
for index = 1:size(cases, 1)
    noisy = with_free_noise(dynamics, cases(index, 1), cases(index, 2));
    analysis = AeropendulumNoiseProfileAnalysis(cfg, protocol, noisy, ...
        @(~, ~, ~, ~) error('Test:UnexpectedAcquisition', 'No new capture is needed.'));
    result = analysis.run();

    verifyTrue(testCase, result.Checks.ResponseSpanUsable);
    verifyTrue(testCase, result.Checks.SpectralBandResolved);
    verifyEqual(testCase, result.Checks.NoiseAmplitudeClean, index == 2);
    verifyEqual(testCase, result.Checks.InBandNoiseClean, index == 1);
    verifyFalse(testCase, result.SignalIsClean);
    verifyError(testCase, @() NoiseProfileAnalysis.require_clean_signal(result), ...
        'NoiseProfile:SignalNotClean');
end
end

function testAcquiresNeededBoundedFreeCapture(testCase)
[cfg, protocol, dynamics] = fixture();
dynamics.SettlingTime = 3;
calls = 0;
analysis = AeropendulumNoiseProfileAnalysis(cfg, protocol, dynamics, @acquire);
capture = analysis.prepare_free_capture();
verifyEqual(testCase, calls, 1);
result = analysis.run(capture);

verifyEqual(testCase, calls, 1);
verifyEqual(testCase, result.FreeCapture, capture);
verifyTrue(testCase, result.Free.Spectrum.SpectralBandResolved);
verifyTrue(testCase, result.SignalIsClean);
verifyEqual(testCase, unique(double(capture.RawRun.u)), ...
    [dynamics.BaselineCommand; dynamics.StepCommand]);

    function rawRun = acquire(actualCfg, actualProtocol, input, runName)
        calls = calls + 1;
        verifyEqual(testCase, calls, 1);
        verifyEqual(testCase, actualProtocol, protocol);
        verifyNotEmpty(testCase, runName);
        time = (0:numel(input)-1).' / actualCfg.mcu.sampleRateHz;
        pitch = 1.6-.2*(double(input) == dynamics.StepCommand) + .001*cos(2*pi*13*time);
        rawRun = make_run(actualCfg.mcu.sampleRateHz, input, pitch);
    end
end

function testShortSettledTailAcquiresOneBoundedFreeStep(testCase)
[cfg, protocol, dynamics] = fixture();
cfg.mcu.sampleRateHz = 300;
fs = cfg.mcu.sampleRateHz;
time = (0:6*fs-1).' / fs;
input = 1000 + 133*(time >= 1);
pitch = 1.6-.7*(time >= 1);
dynamics.RawRun = make_run(fs, input, pitch);
dynamics.TimeSeconds = time;
dynamics.StepCommand = 1133;
dynamics.SettlingTime = 4.6836;
dynamics.BandwidthHz = 1.2463;
dynamics.BandwidthUpperConfidenceHz = 1.26;
minimumCount = ceil(3*fs/dynamics.BandwidthUpperConfidenceHz);
settlingCount = ceil(fs*dynamics.SettlingTime);
calls = 0;
analysis = AeropendulumNoiseProfileAnalysis(cfg, protocol, dynamics, @acquire);
capture = analysis.prepare_free_capture();

verifyEqual(testCase, calls, 1);
command = double(capture.RawRun.u);
edges = [1; find(diff(command) ~= 0)+1];
verifyEqual(testCase, command(edges), [1000; 1133; 1000]);
verifyGreaterThanOrEqual(testCase, edges(2)-1, settlingCount+minimumCount);
verifyGreaterThanOrEqual(testCase, edges(3)-edges(2), settlingCount+minimumCount);
verifyGreaterThanOrEqual(testCase, numel(capture.BaselineIndices), minimumCount);
verifyEqual(testCase, numel(capture.SettledIndices), 3*minimumCount);
verifyGreaterThan(testCase, min(capture.BaselineIndices), settlingCount);
verifyLessThan(testCase, max(capture.BaselineIndices), edges(2));
verifyGreaterThanOrEqual(testCase, min(capture.SettledIndices), edges(2)+settlingCount);
verifyLessThan(testCase, max(capture.SettledIndices), edges(3));
verifyEqual(testCase, command(capture.BaselineIndices), ...
    1000*ones(numel(capture.BaselineIndices), 1));
verifyEqual(testCase, command(capture.SettledIndices), ...
    1133*ones(numel(capture.SettledIndices), 1));

result = analysis.run(capture);
verifyEqual(testCase, calls, 1);
verifyEqual(testCase, result.FreeCapture, capture);
verifyEqual(testCase, result.Off.Mean, 1.6, 'AbsTol', .002);
verifyEqual(testCase, result.Free.Mean, .9, 'AbsTol', .002);
verifyTrue(testCase, result.Free.Spectrum.SpectralBandResolved);
verifyLessThan(testCase, result.Free.RmsNoise, .002);
verifyGreaterThan(testCase, std(capture.RawRun.y(capture.SettledIndices, 2)), .1);
verifyTrue(testCase, result.SignalIsClean);

    function rawRun = acquire(~, actualProtocol, appliedInput, runName)
        calls = calls+1;
        verifyEqual(testCase, actualProtocol, protocol);
        verifyNotEmpty(testCase, runName);
        if calls == 1
            applied = double(appliedInput(:));
            transitions = [1; find(diff(applied) ~= 0)+1];
            freeTime = (0:numel(applied)-1).' / fs;
            primary = 1.6-.7*(applied == 1133) + .001*cos(2*pi*17*freeTime);
            primary(1:settlingCount) = 2.5;
            firstPowered = transitions(2);
            primary(firstPowered:firstPowered+settlingCount-1) = -.5;
            primary(transitions(3):end) = 3;
            rawRun = make_run(fs, appliedInput, primary);
            rawRun.y(:, 2) = primary+.2*sin(2*pi*43*freeTime);
        end
    end
end

function testHighFrequencyFreeNoiseFailsTotalRmsOnly(testCase)
[cfg, protocol, dynamics] = fixture();
dynamics = with_free_noise(dynamics, .025, 17);
analysis = AeropendulumNoiseProfileAnalysis(cfg, protocol, dynamics, ...
    @(~, ~, ~, ~) error('Test:UnexpectedAcquisition', 'No acquisition expected.'));
result = analysis.run();

verifyTrue(testCase, result.Checks.ResponseSpanUsable);
verifyFalse(testCase, result.Checks.NoiseAmplitudeClean);
verifyTrue(testCase, result.Checks.InBandNoiseClean);
verifyFalse(testCase, result.SignalIsClean);
verifyError(testCase, @() NoiseProfileAnalysis.require_clean_signal(result), ...
    'NoiseProfile:SignalNotClean');
end

function testLowFrequencyFreeNoiseFailsInBandOnly(testCase)
[cfg, protocol, dynamics] = fixture();
dynamics = with_free_noise(dynamics, .006, 1.5);
analysis = AeropendulumNoiseProfileAnalysis(cfg, protocol, dynamics, ...
    @(~, ~, ~, ~) error('Test:UnexpectedAcquisition', 'No acquisition expected.'));
result = analysis.run();

verifyTrue(testCase, result.Checks.ResponseSpanUsable);
verifyTrue(testCase, result.Checks.NoiseAmplitudeClean);
verifyTrue(testCase, result.Checks.SpectralBandResolved);
verifyFalse(testCase, result.Checks.InBandNoiseClean);
verifyFalse(testCase, result.SignalIsClean);
verifyError(testCase, @() NoiseProfileAnalysis.require_clean_signal(result), ...
    'NoiseProfile:SignalNotClean');
end

function testMissingFreeSteadyWindowDoesNotAcquireAnotherFreeCapture(testCase)
[cfg, protocol, dynamics] = fixture();
keep = dynamics.TimeSeconds < dynamics.StepStartTime + dynamics.SettlingTime;
dynamics.TimeSeconds = dynamics.TimeSeconds(keep);
dynamics.RawRun.t = dynamics.RawRun.t(keep);
dynamics.RawRun.u = dynamics.RawRun.u(keep);
dynamics.RawRun.y = dynamics.RawRun.y(keep, :);
calls = 0;
analysis = AeropendulumNoiseProfileAnalysis(cfg, protocol, dynamics, @acquire);
result = analysis.run();

verifyEmpty(testCase, result.Free);
verifyNotEmpty(testCase, result.Off);
verifyEqual(testCase, calls, 0);
verifyFalse(testCase, result.Checks.ResponseSpanUsable);
verifyFalse(testCase, result.SignalIsClean);
verifyError(testCase, @() NoiseProfileAnalysis.require_clean_signal(result), ...
    'NoiseProfile:SignalNotClean');

    function rawRun = acquire(actualCfg, ~, input, ~)
        calls = calls + 1;
        error('Test:UnexpectedAcquisition', 'No acquisition expected.');
    end
end

function testNoiseGateUsesFilteredPrimaryInsteadOfRawDiagnostic(testCase)
[cfg, protocol, dynamics] = fixture();
time = dynamics.TimeSeconds;
dynamics.RawRun.y(:, 2) = dynamics.RawRun.y(:, 1) + .2*sin(2*pi*17*time);
analysis = AeropendulumNoiseProfileAnalysis(cfg, protocol, dynamics, @acquire);
result = analysis.run();

verifyTrue(testCase, result.SignalIsClean);
verifyLessThan(testCase, result.Free.RmsNoise, .002);
free = time >= dynamics.StepStartTime + dynamics.SettlingTime;
verifyGreaterThan(testCase, std(dynamics.RawRun.y(free, 2)), .1);
NoiseProfileAnalysis.require_clean_signal(result);

    function rawRun = acquire(actualCfg, ~, input, ~)
        rawRun = make_run(actualCfg.mcu.sampleRateHz, input, zeros(size(input)));
        rawTime = signals.RunData.elapsed_time_seconds(rawRun.t);
        rawRun.y(:, 2) = rawRun.y(:, 1) + .2*sin(2*pi*17*rawTime);
    end
end

function testSuccessiveWindowsExposeDecayingOscillationWithoutSelectingQuietTail(testCase)
[cfg, ~, dynamics] = fixture();
settled = dynamics.TimeSeconds >= dynamics.StepStartTime+dynamics.SettlingTime;
time = dynamics.TimeSeconds(settled);
elapsed = time-time(1);
pitch = 1.4 + .08*exp(-elapsed/.8).*sin(2*pi*(5/3)*elapsed);
dynamics.RawRun.y(settled, :) = [pitch, pitch];
result = AeropendulumNoiseProfileAnalysis.analyze_captures( ...
    cfg, dynamics);
summary = result.FreeWindowSummary;
verifyEqual(testCase, height(summary), 3);
verifyTrue(testCase, all(summary.SpectralBandResolved));
verifyGreaterThan(testCase, summary.InBandRmsRadians(1), 5*summary.InBandRmsRadians(end));
verifyGreaterThan(testCase, summary.RmsNoiseRadians(1), 5*summary.RmsNoiseRadians(end));
verifyGreaterThan(testCase, summary.StartAfterStepSeconds(2:end), summary.EndAfterStepSeconds(1:end-1));
verifyEqual(testCase, sum(summary.WindowSeconds), nnz(settled)/cfg.mcu.sampleRateHz, 'AbsTol', 1e-12);
verifyFalse(testCase, result.SignalIsClean);
verifyEqual(testCase, numel(result.Free.Residual), nnz(settled));
end

function testSuccessiveWindowsExposePersistentInBandNoise(testCase)
[cfg, ~, dynamics] = fixture();
dynamics = with_free_noise(dynamics, .01, 5/3);
result = AeropendulumNoiseProfileAnalysis.analyze_captures( ...
    cfg, dynamics);
summary = result.FreeWindowSummary;
verifyEqual(testCase, height(summary), 3);
verifyGreaterThan(testCase, summary.InBandRmsRadians(end), .8*summary.InBandRmsRadians(1));
verifyFalse(testCase, result.Checks.InBandNoiseClean);
verifyFalse(testCase, result.SignalIsClean);
end

function testTransientWindowIsReportedButExcludedFromEstablishedSteadyNoise(testCase)
[cfg, ~, dynamics] = fixture();
settled = find(dynamics.TimeSeconds >= dynamics.StepStartTime+dynamics.SettlingTime);
first = settled(1:floor(numel(settled)/3));
dynamics.RawRun.y(first, 1) = dynamics.RawRun.y(first, 1)+linspace(.02, 0, numel(first)).';
result = AeropendulumNoiseProfileAnalysis.analyze_captures( ...
    cfg, dynamics);
verifyTrue(testCase, result.SteadyState.Established);
verifyEqual(testCase, result.FreeWindowSummary.UsedForSteadyNoise, [false; true; true]);
verifyEqual(testCase, result.SteadyIndices, settled(numel(first)+1:end));
verifyEqual(testCase, numel(result.Free.Residual), numel(result.SteadyIndices));
verifyTrue(testCase, result.SignalIsClean);
end

function testStableSuffixSelectionDoesNotAcceptQuietMiddleOrOngoingDrift(testCase)
settings = struct('minimumConsecutiveWindows', 2, ...
    'maximumDriftToResponseSpanRatio', .01, 'maximumRmsVariationFraction', .25);
windows = table(true(4, 1), [0;0;0;.02], zeros(4, 1), .08*ones(4, 1), .02*ones(4, 1), ...
    'VariableNames', {'SpectralBandResolved','DriftSpanRadians','MeanPitchRadians','RmsNoiseRadians','InBandRmsRadians'});
selection = AeropendulumSteadyWindowSelection.run(windows, .6, settings);
verifyFalse(testCase, selection.Established);
% Stable noise can be large: stationarity does not establish cleanliness.
windows.DriftSpanRadians(:) = 0;
selection = AeropendulumSteadyWindowSelection.run(windows, .6, settings);
verifyTrue(testCase, selection.Established);
verifyEqual(testCase, selection.FirstWindow, 1);
end

function dynamics = with_free_noise(dynamics, amplitude, frequencyHz)
free = dynamics.TimeSeconds >= dynamics.StepStartTime + dynamics.SettlingTime;
pitch = 1.4 + amplitude*sin(2*pi*frequencyHz*dynamics.TimeSeconds(free));
dynamics.RawRun.y(free, :) = [pitch, pitch];
end

function verify_native_spectrum(testCase, stats, sampleCount, sampleRateHz)
verifyEqual(testCase, numel(stats.Residual), sampleCount);
verifyEqual(testCase, numel(stats.Spectrum.FrequencyHz), floor(sampleCount/2) + 1);
verifyEqual(testCase, numel(stats.Spectrum.MeanPowerDensity), floor(sampleCount/2) + 1);
verifyEqual(testCase, stats.Spectrum.FrequencyResolutionHz, sampleRateHz/sampleCount, 'RelTol', 1e-12);
end

function rawRun = make_run(sampleRateHz, input, pitch)
rawRun = struct('t', (0:numel(input)-1).' * 1e6/sampleRateHz, ...
    'u', double(input(:)), 'y', [pitch(:), pitch(:)]);
end

function [cfg, protocol, dynamics] = fixture()
root = fileparts(which('setup_sys_id_paths'));
cfg = config.ProjectConfig.build_cfg(fullfile(root, ...
    'sys_id', 'plants', 'aeropendulum', 'config.json'));
cfg.mcu.sampleRateHz = 100;
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
time = (0:1/cfg.mcu.sampleRateHz:5).';
input = 1000 + 150 * (time >= 1);
pitch = 1.6 - .2 * (time >= 1) + .001 * cos(2*pi*13*time);
dynamics = struct('RawRun', make_run(cfg.mcu.sampleRateHz, input, pitch), ...
    'TimeSeconds', time, 'StepStartTime', 1, 'SettlingTime', .4, ...
    'StepCommand', 1150, 'BaselineCommand', 1000, ...
    'BandwidthHz', 2, 'BandwidthUpperConfidenceHz', 2.5);
end
