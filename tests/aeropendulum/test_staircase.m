function tests = test_staircase
tests = functiontests(localfunctions);
end

function testOneNormalCaptureHasFixedMonotonePlateausAndExactCeiling(testCase)
[cfg, protocol] = fixture();
calls = 0;
acquirer = AeropendulumOutputSanityPolicy(cfg,protocol,@acquire);
result = acquirer.capture(signals.ActuatorInput.lower_limit(cfg.actuators));
verifyEqual(testCase, calls, 1);
verifyEqual(testCase, protocol.outputColumnCount, 2);
verifyEqual(testCase, string({cfg.outputs.name}), ["filteredPitchAngle", "rawPitchAngle"]);
verifyEqual(testCase, string({cfg.outputs.signalType}), ["direct", "diagnostic"]);
verifyEqual(testCase, size(result.RawRun.y, 2), protocol.outputColumnCount);
verifyEqual(testCase, result.Commands, (1010:10:1200).');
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
[cfg, protocol] = fixture();
acquirer = AeropendulumOutputSanityPolicy(cfg,protocol,@transient_response);
result = acquirer.capture(signals.ActuatorInput.lower_limit(cfg.actuators));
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
[cfg, protocol] = fixture();
acquirer = AeropendulumOutputSanityPolicy(cfg,protocol,@response);
result = acquirer.capture(1090);
verifyEqual(testCase, result.Commands, (1090:10:1200).');
verifyEqual(testCase, double(result.InputVector(1:result.PlateauStarts(1)-1)), ...
    1000*ones(round(AeropendulumOutputSanityPolicy.BaselineDurationSeconds*cfg.mcu.sampleRateHz), 1));
end

function testConfiguredActuatorCeilingIsIndependentOfStepCommand(testCase)
[cfg,protocol]=fixture();
cfg.actuators.upperLimit=1004;
acquirer=AeropendulumOutputSanityPolicy(cfg,protocol,@response);
result=acquirer.capture(signals.ActuatorInput.lower_limit(cfg.actuators));
verifyEqual(testCase,result.Commands,1004);
end

function testPartialCaptureRetainsOnlyObservedHolds(testCase)
[cfg,protocol]=fixture();
acquirer=AeropendulumOutputSanityPolicy(cfg,protocol,@partial_response);
result=acquirer.capture(signals.ActuatorInput.lower_limit(cfg.actuators));
verifyEqual(testCase,result.Commands,(1010:10:1050)');
verifyEqual(testCase,numel(result.InputVector),numel(result.RawRun.t));
end

function testSanityDoesNotRequireReachingFortyFiveDegrees(testCase)
[cfg, protocol] = fixture();
analysis = AeropendulumOutputSanityPolicy(cfg,protocol,@response);
result = analysis.run();
verifyTrue(testCase, result.Passed);
verifyGreaterThan(testCase, max(result.Excursions), result.MovementThreshold);
verifyLessThan(testCase, max(result.Excursions), pi/4);
end

function testSanityDiscoversEitherDirectionFromFilteredMeasurement(testCase)
[cfg,protocol]=fixture();
for direction=[-1 1]
    analysis=AeropendulumOutputSanityPolicy(cfg,protocol,@acquire);
    result=analysis.run();
    verifyTrue(testCase,result.Passed);
    verifyEqual(testCase,result.OutputDirection,direction);
end
    function raw=acquire(actualCfg,actualProtocol,input,name)
        raw=response(actualCfg,actualProtocol,input,name);
        raw.y(:,1)=1.6+direction*.0002*(double(input)-1000);
        raw.y(:,2)=1.6-direction*(double(input)-1000);
    end
end

function testSanityRejectsDirectionReversalAfterDiscovery(testCase)
[cfg,protocol]=fixture();
analysis=AeropendulumOutputSanityPolicy(cfg,protocol,@acquire);
verifyError(testCase,@() analysis.run(),'OutputSanity:ChecksFailed');
    function raw=acquire(actualCfg,actualProtocol,input,name)
        raw=response(actualCfg,actualProtocol,input,name);
        reverse=double(input)>mean(signals.ActuatorInput.configured_input_limits(actualCfg.actuators));
        raw.y(reverse,1)=1.6+.0002*(double(input(reverse))-1000);
    end
end

function testSanityRejectsNoResponse(testCase)
[cfg, protocol] = fixture();
analysis = AeropendulumOutputSanityPolicy(cfg,protocol,@flat_response);
verifyError(testCase, @() analysis.run(), 'OutputSanity:ChecksFailed');
end

function testSanityAcceptsExcursionBeyondConfiguredLimit(testCase)
[cfg, protocol] = fixture();
analysis = AeropendulumOutputSanityPolicy(cfg,protocol,@excessive_response);
result = analysis.run();
verifyTrue(testCase, result.Passed);
verifyGreaterThan(testCase, max(result.Excursions), ...
    deg2rad(cfg.safeStep.maximumExcursionFromHangingDegrees));
end

function testLiteralStepUsesSharedPlannerAndConfiguredActuatorRange(testCase)
[cfg,protocol]=fixture();
cfg.actuators.upperLimit=1120;
planner=SystemDynamicsPlanner(1130,cfg,protocol);
verifyError(testCase,@() planner.run(),'SYSID:InputValueOutsideConfiguredRange');
cfg.actuators.upperLimit=1130;
planner=SystemDynamicsPlanner(1130,cfg,protocol);
plan=planner.run();
verifyEqual(testCase,plan.Candidates(1).StepCommand,1130);
verifyEqual(testCase,plan.Candidates(1).BaselineCommand,1000);
end

function rawRun = response(cfg, ~, input, ~)
pitch = 1.6-.0002*(double(input)-1000);
rawRun = struct('t', (0:numel(input)-1).'*1e6/cfg.mcu.sampleRateHz, ...
    'u', double(input), 'y', [pitch pitch]);
end

function rawRun=partial_response(cfg,protocol,input,name)
rawRun=response(cfg,protocol,input,name);
last=find(rawRun.u==1050,1,'last');
rawRun.t=rawRun.t(1:last);rawRun.u=rawRun.u(1:last);rawRun.y=rawRun.y(1:last,:);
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

function [cfg, protocol] = fixture()
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'aeropendulum', 'config.json'));
% Fixed synthetic range for the staircase expectations in this fixture.
cfg.actuators.lowerLimit=1000;
cfg.actuators.upperLimit=1200;
cfg.mcu.sampleRateHz = 100;
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
end
