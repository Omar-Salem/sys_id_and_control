function tests = test_adaptive_noise_hold
tests = functiontests(localfunctions);
end

function testExtendsOneContinuousStepUntilFinalWindowsStabilize(testCase)
[cfg, protocol, dynamics, profile] = fixture();
read = @(varargin) simulate(cfg, dynamics, profile, [1 1.03 .99 .99 .99 .99], .001, varargin{:});
capture = AeropendulumNoiseHoldAcquisition.run(cfg, protocol, dynamics, profile, read);
result = AeropendulumNoiseProfileAnalysis.analyze_captures(cfg, dynamics, capture);
verifyTrue(testCase, result.SteadyState.Established);
verifyFalse(testCase, capture.ObservationLimitReached);
verifyEqual(testCase, height(result.FreeWindowSummary), 4);
verifyEqual(testCase, result.FreeWindowSummary.UsedForSteadyNoise, [false;false;true;true]);
verifyEqual(testCase, numel(capture.SettledIndices), 4*profile.WindowSampleCount);
u = double(capture.RawRun.u);
verifyEqual(testCase, u([1;find(diff(u)~=0)+1]), [1000;1133;1000]);
end

function testFilterReplayLocksTheAdaptiveAcceptedInterval(testCase)
[cfg, protocol, dynamics, profile] = fixture();
read = @(varargin) simulate(cfg, dynamics, profile, [1 1.03 .99 .99 .99 .99], .001, varargin{:});
capture = AeropendulumNoiseHoldAcquisition.run(cfg, protocol, dynamics, profile, read);
noise = AeropendulumNoiseProfileAnalysis.analyze_captures(cfg, dynamics, capture);
noise.FreeCapture = capture;
policy = AeropendulumFilterDesignPolicy(cfg, dynamics, noise);
evidence = policy.prepare();
verifyEqual(testCase, height(evidence.Assessment.FreeWindowSummary), 4);
output = capture.RawRun.y(:,1);
third = capture.SettledIndices(2*profile.WindowSampleCount+(1:profile.WindowSampleCount));
output(third) = output(third)+.04;
replayed = policy.assess(output);
verifyFalse(testCase, replayed.SteadyState.Established);
verifyFalse(testCase, replayed.SignalIsClean);
end

function testStopsAtCapAndKeepsAllFailedWindows(testCase)
[cfg, protocol, dynamics, profile] = fixture();
read = @(varargin) simulate(cfg, dynamics, profile, [1 1.03 1 1.03 1 1.03], .001, varargin{:});
capture = AeropendulumNoiseHoldAcquisition.run(cfg, protocol, dynamics, profile, read);
result = AeropendulumNoiseProfileAnalysis.analyze_captures(cfg, dynamics, capture);
verifyTrue(testCase, capture.ObservationLimitReached);
verifyFalse(testCase, result.SteadyState.Established);
verifyEqual(testCase, height(result.FreeWindowSummary), 6);
verifyTrue(testCase, contains(result.SteadyState.Reason, 'between-window mean change'));
verifyGreaterThan(testCase, result.SteadyState.Diagnostics.MeanRange(end), ...
    result.SteadyState.Diagnostics.DriftAndMeanLimit(end));
verifyFalse(testCase, any(result.FreeWindowSummary.UsedForSteadyNoise));
verifyEqual(testCase, capture.RawRun.u(end), 1000);
end

function testDoesNotExtendToSearchForQuietWindows(testCase)
[cfg, protocol, dynamics, profile] = fixture();
read = @(varargin) simulate(cfg, dynamics, profile, ones(1,6), .06, varargin{:});
capture = AeropendulumNoiseHoldAcquisition.run(cfg, protocol, dynamics, profile, read);
result = AeropendulumNoiseProfileAnalysis.analyze_captures(cfg, dynamics, capture);
verifyTrue(testCase, result.SteadyState.Established);
verifyFalse(testCase, result.SignalIsClean);
verifyEqual(testCase, height(result.FreeWindowSummary), 3);
verifyFalse(testCase, capture.ObservationLimitReached);
end

function testAdaptivePreparationReusesOnlyAnEstablishedStep(testCase)
[cfg, protocol, dynamics, profile] = fixture();
read = @(varargin) simulate(cfg, dynamics, profile, ones(1,6), .001, varargin{:});
capture = AeropendulumNoiseHoldAcquisition.run(cfg, protocol, dynamics, profile, read);
dynamics.RawRun = capture.RawRun;
dynamics.TimeSeconds = signals.RunData.elapsed_time_seconds(capture.RawRun.t);
start = find(capture.RawRun.u==1133,1);
dynamics.StepStartTime = dynamics.TimeSeconds(start);
analysis = AeropendulumNoiseProfileAnalysis(cfg, protocol, dynamics);
reused = analysis.prepare_adaptive_free_capture(@(~,~,~,~) error('Test:UnexpectedAcquisition','Reuse expected.'));
verifyEqual(testCase, reused.RawRun, capture.RawRun);
end

function raw = simulate(cfg, dynamics, profile, means, amplitude, ~, protocol, initial, maximum, ~, provider, stop, recovery, ~)
fs = cfg.mcu.sampleRateHz;
raw = struct('t',zeros(0,1),'u',zeros(0,1),'y',zeros(0,protocol.outputColumnCount));
powered = 0;
for index = 1:maximum
    command = provider(raw);
    pitch = 1.6;
    if command == dynamics.StepCommand
        powered = powered+1;
        window = max(1,ceil((powered-profile.SettlingSampleCount)/profile.WindowSampleCount));
        pitch = means(min(window,numel(means)))+amplitude*cos(2*pi*10*powered/fs);
    end
    raw.t(end+1,1) = (index-1)/fs*1e6;
    raw.u(end+1,1) = command;
    raw.y(end+1,:) = repmat(pitch,1,protocol.outputColumnCount);
    if stop(raw)
        tail = recovery(raw);
        n = numel(raw.t);
        raw.t = [raw.t; (n:n+numel(tail)-1).'/fs*1e6];
        raw.u = [raw.u; tail];
        raw.y = [raw.y; repmat(1.6,numel(tail),protocol.outputColumnCount)];
        break
    end
end
assert(initial==1000);
raw.requestedInput = raw.u;
end

function [cfg, protocol, dynamics, profile] = fixture()
root = fileparts(which('setup_sys_id_paths'));
cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz = 50;
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
dynamics = struct('StepCommand',1133,'BaselineCommand',1000, ...
    'SettlingTime',.4,'BandwidthHz',2,'BandwidthUpperConfidenceHz',2);
profile = struct('HoldSampleCount',95,'SettlingSampleCount',20,'WindowSampleCount',75);
end
