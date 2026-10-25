function tests = test_staircase
tests = functiontests(localfunctions);
end

function testOneNormalCaptureHasFixedMonotonePlateausAndExactCeiling(testCase)
[cfg, protocol, map] = fixture();
calls = 0;
acquirer = AeropendulumStaircaseAcquisition(cfg, protocol, map, @acquire);
result = acquirer.run();
verifyEqual(testCase, calls, 1);
verifyEqual(testCase, protocol.outputColumnCount, 2);
verifyEqual(testCase, string({cfg.outputs.name}), ["filteredPitchAngle", "rawPitchAngle"]);
verifyEqual(testCase, string({cfg.outputs.signalType}), ["direct", "diagnostic"]);
verifyEqual(testCase, size(result.RawRun.y, 2), protocol.outputColumnCount);
verifyEqual(testCase, result.CommandsUs, [(1010:10:1160).'; 1161]);
verifyEqual(testCase, result.CommandsUs(end), result.StepSelection.CommandUs);
verifyEqual(testCase, result.RawRun.u, double(result.InputVector));
verifyEqual(testCase, result.PlateauEnds-result.PlateauStarts+1, ...
    repmat(round(AeropendulumStaircaseAcquisition.PlateauDurationSeconds*cfg.mcu.sampleRateHz), numel(result.CommandsUs), 1));
first = result.PlateauStarts(1);
last = result.PlateauEnds(end);
verifyEqual(testCase, first-1, round(AeropendulumStaircaseAcquisition.BaselineDurationSeconds*cfg.mcu.sampleRateHz));
verifyEqual(testCase, numel(result.InputVector)-last, ...
    round(AeropendulumStaircaseAcquisition.MotorOffTailSeconds*cfg.mcu.sampleRateHz));
verifyEqual(testCase, double(result.InputVector([1:first-1, last+1:end])), ...
    1000*ones(first-1+numel(result.InputVector)-last, 1));
verifyGreaterThan(testCase, double(result.InputVector(first:last)), ...
    1000*ones(last-first+1, 1));
verifyGreaterThanOrEqual(testCase, diff(double(result.InputVector(first:last))), ...
    zeros(last-first, 1));

    function rawRun = acquire(actualCfg, actualProtocol, input, runName)
        calls = calls+1;
        verifyEqual(testCase, actualCfg, cfg);
        verifyEqual(testCase, actualProtocol, protocol);
        verifyNotEmpty(testCase, runName);
        rawRun = response(actualCfg, actualProtocol, input, runName);
    end
end

function testExcursionUsesHangingBaselineAndFinalMeasurementWindow(testCase)
[cfg, protocol, map] = fixture();
acquirer = AeropendulumStaircaseAcquisition(cfg, protocol, map, @transient_response);
result = acquirer.run();
expected = .0002*(result.CommandsUs-1000);
verifyEqual(testCase, result.BaselineAngleRadians, 1.6, 'AbsTol', 1e-12);
verifyEqual(testCase, result.BaselineNoiseSigmaRadians, 0, 'AbsTol', 1e-12);
verifyEqual(testCase, result.ExcursionsRadians, expected, 'AbsTol', 1e-12);
verifyEqual(testCase, result.WindowExcursionsRadians, ...
    [.05*ones(size(expected)), expected], 'AbsTol', 1e-12);
verifyEqual(testCase, result.MovementThresholdRadians, ...
    deg2rad(cfg.validation.movementDiscovery.minimumMovementDegrees), 'AbsTol', 1e-12);
end

function testSavedStartStillIncludesMotorOffBaseline(testCase)
[cfg, protocol, map] = fixture();
acquirer = AeropendulumStaircaseAcquisition(cfg, protocol, map, @response);
result = acquirer.run(1090);
verifyEqual(testCase, result.CommandsUs, [(1090:10:1160).'; 1161]);
verifyEqual(testCase, double(result.InputVector(1:result.PlateauStarts(1)-1)), ...
    1000*ones(round(AeropendulumStaircaseAcquisition.BaselineDurationSeconds*cfg.mcu.sampleRateHz), 1));
end

function testCeilingBelowOnePercentIncrementIsNeverExceeded(testCase)
[cfg, protocol, ~] = fixture();
map = pchip([1000 1005 1200], [0 .0001 1000]);
acquirer = AeropendulumStaircaseAcquisition(cfg, protocol, map, @response);
result = acquirer.run();
verifyEqual(testCase, result.StepSelection.CommandUs, 1004);
verifyEqual(testCase, result.CommandsUs, 1004);
verifyEqual(testCase, max(double(result.InputVector)), 1004);
end

function testSanityDoesNotRequireReachingFortyFiveDegrees(testCase)
[cfg, protocol, map] = fixture();
analysis = AeropendulumOutputSanityAnalysis(cfg, protocol, map, @response);
result = analysis.run();
verifyTrue(testCase, result.Passed);
verifyGreaterThan(testCase, max(result.ExcursionsRadians), result.MovementThresholdRadians);
verifyLessThan(testCase, max(result.ExcursionsRadians), pi/4);
end

function testSanityRejectsNoResponse(testCase)
[cfg, protocol, map] = fixture();
analysis = AeropendulumOutputSanityAnalysis(cfg, protocol, map, @flat_response);
verifyError(testCase, @() analysis.run(), 'AeropendulumSanity:ChecksFailed');
end

function testSanityAcceptsExcursionBeyondConfiguredLimit(testCase)
[cfg, protocol, map] = fixture();
analysis = AeropendulumOutputSanityAnalysis(cfg, protocol, map, @excessive_response);
result = analysis.run();
verifyTrue(testCase, result.Passed);
verifyGreaterThan(testCase, max(result.ExcursionsRadians), ...
    deg2rad(cfg.safeStep.maximumExcursionFromHangingDegrees));
end

function rawRun = response(cfg, ~, input, ~)
pitch = 1.6-.0002*(double(input)-1000);
rawRun = struct('t', (0:numel(input)-1).'*1e6/cfg.mcu.sampleRateHz, ...
    'u', double(input), 'y', [pitch pitch]);
end

function rawRun = transient_response(cfg, protocol, input, runName)
rawRun = response(cfg, protocol, input, runName);
starts = [1; find(diff(double(input)) ~= 0)+1];
for index = 1:numel(starts)
    first = starts(index);
    if input(first) > 1000
        finalWindowCount = round(AeropendulumStaircaseAcquisition.MeasurementWindowSeconds*cfg.mcu.sampleRateHz);
        rawRun.y(first:first+finalWindowCount-1, :) = 1.55;
    end
end
end

function rawRun = flat_response(cfg, protocol, input, runName)
rawRun = response(cfg, protocol, input, runName);
rawRun.y(:) = 1.6;
end

function rawRun = excessive_response(cfg, protocol, input, runName)
rawRun = flat_response(cfg, protocol, input, runName);
rawRun.y(input > 1000, :) = 1.6-pi/3;
end

function [cfg, protocol, map] = fixture()
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'aeropendulum', 'config.json'));
cfg.mcu.sampleRateHz = 100;
cfg.safeStep.commandBackoffFraction = .15;
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
map = pchip([1000 1010 1190], [0 .0001 .003]);
end
