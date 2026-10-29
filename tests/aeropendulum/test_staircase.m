function tests = test_staircase
tests = functiontests(localfunctions);
end

function testOneNormalCaptureHasFixedMonotonePlateausAndExactCeiling(testCase)
[cfg, protocol, selection] = fixture();
calls = 0;
acquirer = OutputSanityAnalysis(cfg,protocol,@acquire,AeropendulumOutputSanityPolicy(selection));
result = acquirer.capture();
verifyEqual(testCase, calls, 1);
verifyEqual(testCase, protocol.outputColumnCount, 2);
verifyEqual(testCase, string({cfg.outputs.name}), ["filteredPitchAngle", "rawPitchAngle"]);
verifyEqual(testCase, string({cfg.outputs.signalType}), ["direct", "diagnostic"]);
verifyEqual(testCase, size(result.RawRun.y, 2), protocol.outputColumnCount);
verifyEqual(testCase, result.Commands, (1010:10:1130).');
verifyEqual(testCase, result.Commands(end), result.StepCommand);
verifyEqual(testCase, result.RawRun.u, double(result.InputVector));
verifyEqual(testCase, result.PlateauEnds-result.PlateauStarts+1, ...
    repmat(round(AeropendulumOutputSanityPolicy.PlateauDurationSeconds*cfg.mcu.sampleRateHz), numel(result.Commands), 1));
first = result.PlateauStarts(1);
last = result.PlateauEnds(end);
verifyEqual(testCase, first-1, round(AeropendulumOutputSanityPolicy.BaselineDurationSeconds*cfg.mcu.sampleRateHz));
verifyEqual(testCase, numel(result.InputVector)-last, ...
    round(AeropendulumOutputSanityPolicy.MotorOffTailSeconds*cfg.mcu.sampleRateHz));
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
[cfg, protocol, selection] = fixture();
acquirer = OutputSanityAnalysis(cfg,protocol,@transient_response,AeropendulumOutputSanityPolicy(selection));
result = acquirer.capture();
expected = .0002*(result.Commands-1000);
verifyEqual(testCase, result.BaselineOutput, 1.6, 'AbsTol', 1e-12);
verifyEqual(testCase, result.BaselineNoiseSigma, 0, 'AbsTol', 1e-12);
verifyEqual(testCase, result.Excursions, expected, 'AbsTol', 1e-12);
verifyEqual(testCase, result.WindowExcursions, ...
    [.05*ones(size(expected)), expected], 'AbsTol', 1e-12);
verifyEqual(testCase, result.MovementThreshold, ...
    sqrt(eps)*1.6, 'AbsTol', 1e-12);
end

function testSavedStartStillIncludesMotorOffBaseline(testCase)
[cfg, protocol, selection] = fixture();
acquirer = OutputSanityAnalysis(cfg,protocol,@response,AeropendulumOutputSanityPolicy(selection));
result = acquirer.capture(1090);
verifyEqual(testCase, result.Commands, (1090:10:1130).');
verifyEqual(testCase, double(result.InputVector(1:result.PlateauStarts(1)-1)), ...
    1000*ones(round(AeropendulumOutputSanityPolicy.BaselineDurationSeconds*cfg.mcu.sampleRateHz), 1));
end

function testCeilingBelowOnePercentIncrementIsNeverExceeded(testCase)
[cfg, protocol, ~] = fixture();
selection = 1004;
acquirer = OutputSanityAnalysis(cfg,protocol,@response,AeropendulumOutputSanityPolicy(selection));
result = acquirer.capture();
verifyEqual(testCase, result.StepCommand, 1004);
verifyEqual(testCase, result.Commands, 1004);
verifyEqual(testCase, max(double(result.InputVector)), 1004);
end

function testSanityDoesNotRequireReachingFortyFiveDegrees(testCase)
[cfg, protocol, selection] = fixture();
analysis = OutputSanityAnalysis(cfg,protocol,@response,AeropendulumOutputSanityPolicy(selection));
result = analysis.run();
verifyTrue(testCase, result.Passed);
verifyGreaterThan(testCase, max(result.Excursions), result.MovementThreshold);
verifyLessThan(testCase, max(result.Excursions), pi/4);
end

function testSanityRejectsNoResponse(testCase)
[cfg, protocol, selection] = fixture();
analysis = OutputSanityAnalysis(cfg,protocol,@flat_response,AeropendulumOutputSanityPolicy(selection));
verifyError(testCase, @() analysis.run(), 'OutputSanity:ChecksFailed');
end

function testSanityAcceptsExcursionBeyondConfiguredLimit(testCase)
[cfg, protocol, selection] = fixture();
analysis = OutputSanityAnalysis(cfg,protocol,@excessive_response,AeropendulumOutputSanityPolicy(selection));
result = analysis.run();
verifyTrue(testCase, result.Passed);
verifyGreaterThan(testCase, max(result.Excursions), ...
    deg2rad(cfg.safeStep.maximumExcursionFromHangingDegrees));
end

function testLiteralStepUsesSharedPlannerAndConfiguredActuatorRange(testCase)
[cfg,protocol,~]=fixture();
cfg.actuators.upperLimit=1120;
planner=SystemDynamicsPlanner(1130,cfg,protocol);
verifyError(testCase,@() planner.run(),'SYSID:InputValueOutsideConfiguredRange');
cfg.actuators.upperLimit=1130;
planner=SystemDynamicsPlanner(1130,cfg,protocol);
plan=planner.run();
verifyEqual(testCase,plan.Candidates(1).StepCommand,1130);
verifyEqual(testCase,plan.Candidates(1).BaselineCommand,1000);
end

function testInvalidCeilingRejectedBeforeAcquisition(testCase)
[cfg,protocol,selection]=fixture();
selection=signals.ActuatorInput.upper_limit(cfg.actuators)+1;
analysis=OutputSanityAnalysis(cfg,protocol,@unexpected_acquisition,AeropendulumOutputSanityPolicy(selection));
verifyError(testCase,@() analysis.run(),'OutputSanity:InvalidStepCommand');
end

function rawRun = unexpected_acquisition(~,~,~,~)
error('Test:UnexpectedAcquisition','Invalid commands must be rejected before hardware use.');
rawRun=struct(); %#ok<UNRCH>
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
        finalWindowCount = round(AeropendulumOutputSanityPolicy.MeasurementWindowSeconds*cfg.mcu.sampleRateHz);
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

function [cfg, protocol, selection] = fixture()
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'aeropendulum', 'config.json'));
cfg.mcu.sampleRateHz = 100;
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
selection = 1130;
end
