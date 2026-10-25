function tests = test_repeatability
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
visibility = get(groot, 'DefaultFigureVisible');
set(groot, 'DefaultFigureVisible', 'off');
testCase.addTeardown(@() set(groot, 'DefaultFigureVisible', visibility));
end

function teardown(~)
close all;
end

function testRepeatsBoundedStepWithMotorOffBeforeAndAfterEachRun(testCase)
[cfg, protocol, dynamics] = fixture();
commandUs = 1133;
calls = 0;
analysis = RepeatabilityAnalysis(AeropendulumRepeatabilityPolicy(commandUs), ...
    cfg, protocol, dynamics, @acquire);
result = analysis.run();

verifyEqual(testCase, calls, 5);
verifyEqual(testCase, numel(result.RawRuns), 5);
verifyEqual(testCase, double(result.ActiveInput), ...
    repmat(commandUs, 5 * cfg.mcu.sampleRateHz, 1));
verifyEqual(testCase, double(result.ResetInput), 1000);
verifyLessThan(testCase, result.Metrics.RepeatabilityNoisePercent, 2);
for index = 1:numel(result.RawRuns)
    verifyEqual(testCase, result.RawRuns{index}.u, double(result.AppliedInput));
    verifyEqual(testCase, double(result.AppliedInput([1 end])), [1000; 1000]);
    verifyLessThanOrEqual(testCase, max(double(result.AppliedInput)), commandUs);
end

    function rawRun = acquire(actualCfg, actualProtocol, input, runName)
        calls = calls + 1;
        verifyEqual(testCase, actualCfg, cfg);
        verifyEqual(testCase, actualProtocol, protocol);
        verifyNotEmpty(testCase, runName);
        rawRun = step_response(actualCfg, input, calls, .001);
    end
end

function testExcessiveRunScatterFailsSharedRepeatabilityGate(testCase)
[cfg, protocol, dynamics] = fixture();
calls = 0;
analysis = RepeatabilityAnalysis(AeropendulumRepeatabilityPolicy(1133), ...
    cfg, protocol, dynamics, @acquire);

verifyError(testCase, @() analysis.run(), 'SYSID:RepeatabilityCriticalFailure');
verifyEqual(testCase, calls, 5);

    function rawRun = acquire(actualCfg, ~, input, ~)
        calls = calls + 1;
        rawRun = step_response(actualCfg, input, calls, .03);
    end
end

function testRepeatabilityUsesFilteredPrimaryInsteadOfRawDiagnostic(testCase)
[cfg, protocol, dynamics] = fixture();
calls = 0;
analysis = RepeatabilityAnalysis(AeropendulumRepeatabilityPolicy(1133), ...
    cfg, protocol, dynamics, @acquire);
result = analysis.run();

verifyLessThan(testCase, result.Metrics.RepeatabilityNoisePercent, 2);
rawDiagnostic = cellfun(@(run) run.y(:, 2), result.AnalysisRuns, ...
    'UniformOutput', false);
diagnosticMetrics = RepeatabilityAnalysis.calculate_metrics( ...
    result.TimeSeconds, cat(2, rawDiagnostic{:}));
verifyGreaterThan(testCase, diagnosticMetrics.RepeatabilityNoisePercent, 5);

    function rawRun = acquire(actualCfg, ~, input, ~)
        calls = calls + 1;
        rawRun = step_response(actualCfg, input, calls, .001);
        rawRun.y(:, 2) = rawRun.y(:, 1) + (calls-3)*.1;
    end
end

function testSettledResetIgnoresEarlierReturnTransient(testCase)
[cfg, ~, ~] = fixture();
time = (0:2*cfg.mcu.sampleRateHz-1).' / cfg.mcu.sampleRateHz;
tailPitch = 1.6 - .5*exp(-time/.2);
rawRun = reset_response(cfg, tailPitch);
policy = AeropendulumRepeatabilityPolicy(1133);

verifyGreaterThan(testCase, range(tailPitch), ...
    deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees));
policy.validate_reset(cfg, rawRun, 1.6);
end

function testMovingResetStopsFurtherPulses(testCase)
[cfg, ~, ~] = fixture();
time = (0:2*cfg.mcu.sampleRateHz-1).' / cfg.mcu.sampleRateHz;
rawRun = reset_response(cfg, 1.6 + .02*sin(2*pi*2*time));
policy = AeropendulumRepeatabilityPolicy(1133);

verifyError(testCase, @() policy.validate_reset(cfg, rawRun, 1.6), ...
    'AeropendulumRepeatability:NotAtRest');
end

function testStableResetAwayFromHangingStopsFurtherPulses(testCase)
[cfg, ~, ~] = fixture();
rawRun = reset_response(cfg, 1.55*ones(2*cfg.mcu.sampleRateHz, 1));
policy = AeropendulumRepeatabilityPolicy(1133);

verifyError(testCase, @() policy.validate_reset(cfg, rawRun, 1.6), ...
    'AeropendulumRepeatability:NotAtRest');
end

function testNonfiniteResetStopsFurtherPulses(testCase)
[cfg, ~, ~] = fixture();
tailPitch = 1.6*ones(2*cfg.mcu.sampleRateHz, 1);
tailPitch(end) = NaN;
rawRun = reset_response(cfg, tailPitch);
policy = AeropendulumRepeatabilityPolicy(1133);

verifyError(testCase, @() policy.validate_reset(cfg, rawRun, 1.6), ...
    'AeropendulumRepeatability:NotAtRest');
end

function testRejectsCommandOutsideConfiguredPoweredRange(testCase)
[cfg, ~, dynamics] = fixture();
limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
for commandUs = [limits(1), limits(2)+1]
    policy = AeropendulumRepeatabilityPolicy(commandUs);
    verifyError(testCase, @() policy.active_input(cfg, (0:.02:1).', ...
        dynamics, cfg.mcu.sampleRateHz), 'Repeatability:InvalidCommandRange');
end
end

function rawRun = reset_response(cfg, tailPitch)
sampleRateHz = cfg.mcu.sampleRateHz;
input = [1000*ones(sampleRateHz, 1); 1133*ones(5*sampleRateHz, 1); ...
    1000*ones(numel(tailPitch), 1)];
pitch = [1.6*ones(sampleRateHz, 1); ones(5*sampleRateHz, 1); tailPitch];
rawRun = struct('t', (0:numel(input)-1).' * 1e6/sampleRateHz, ...
    'u', input, 'y', [pitch, pitch]);
end

function rawRun = step_response(cfg, input, runIndex, runScatter)
time = (0:numel(input)-1).' / cfg.mcu.sampleRateHz;
pitch = 1.6 * ones(size(input));
active = find(double(input) > signals.ActuatorInput.lower_limit(cfg.actuators));
activeTime = (0:numel(active)-1).' / cfg.mcu.sampleRateHz;
pitch(active) = 1.6 - .5 * (1-exp(-activeTime/.3)) + ...
    (runIndex-3) * runScatter;
rawRun = struct('t', time * 1e6, 'u', double(input(:)), ...
    'y', [pitch, pitch]);
end

function [cfg, protocol, dynamics] = fixture()
root = fileparts(which('setup_sys_id_paths'));
cfg = config.ProjectConfig.build_cfg(fullfile(root, ...
    'sys_id', 'plants', 'aeropendulum', 'config.json'));
cfg.mcu.sampleRateHz = 50;
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
dynamics = struct('SettlingTime', 1/cfg.mcu.sampleRateHz, 'BandwidthHz', 2);
end
