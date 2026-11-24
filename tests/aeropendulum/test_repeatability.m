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

function testRepeatsDcMotorTwoToneWithinSelectedCeilingWithMotorOffResets(testCase)
[cfg, protocol, dynamics] = fixture();
commandUs = 1133;
calls = 0;
analysis = RepeatabilityAnalysis(TwoToneRepeatabilityPolicy(commandUs,signals.ActuatorInput.lower_limit(cfg.actuators)), ...
    cfg, protocol, dynamics, @acquire);
result = analysis.run();

verifyEqual(testCase, calls, 5);
verifyEqual(testCase, numel(result.RawRuns), 5);
boundedCfg = cfg;
boundedCfg.actuators.upperLimit = commandUs;
fullRangePolicy = TwoToneRepeatabilityPolicy([],signals.ActuatorInput.lower_limit(cfg.actuators));
time = (0:5*cfg.mcu.sampleRateHz-1).' / cfg.mcu.sampleRateHz;
expected = fullRangePolicy.active_input(boundedCfg, time, dynamics, cfg.mcu.sampleRateHz);
verifyEqual(testCase, result.ActiveInput, expected);
verifyGreaterThan(testCase, numel(unique(result.ActiveInput)), 10);
verifyEqual(testCase, min(double(result.ActiveInput)), 1000);
verifyEqual(testCase, max(double(result.ActiveInput)), commandUs);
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

function testPoweredExcitationKeepsMotorOffReset(testCase)
[cfg,~,dynamics]=fixture();
policy=AeropendulumRepeatabilityPolicy(1100,1133,1000);
time=(0:5*cfg.mcu.sampleRateHz-1).'/cfg.mcu.sampleRateHz;
active=policy.active_input(cfg,time,dynamics,cfg.mcu.sampleRateHz);
verifyEqual(testCase,min(double(active)),1100);
verifyEqual(testCase,max(double(active)),1133);
verifyEqual(testCase,policy.reset_command(cfg),1000);
end

function testOneBadRunCannotHideBehindFourMatchingRuns(testCase)
[cfg,protocol,dynamics]=fixture();
calls=0;
analysis=RepeatabilityAnalysis(AeropendulumRepeatabilityPolicy(1100,1133,1000), ...
    cfg,protocol,dynamics,@acquire);
verifyError(testCase,@() analysis.run(),'SYSID:RepeatabilityCriticalFailure');
    function raw=acquire(actualCfg,~,input,~)
        calls=calls+1;
        raw=step_response(actualCfg,input,3,0);
        if calls==5
            active=double(input)>1000;
            raw.y(active,1)=raw.y(active,1)+.2;
        end
    end
end

function testBriefPeakDoesNotUseP95AcceptanceLimit(testCase)
[cfg,protocol,dynamics]=fixture();
calls=0;
analysis=RepeatabilityAnalysis(AeropendulumRepeatabilityPolicy(1100,1133,1000), ...
    cfg,protocol,dynamics,@acquire);
result=analysis.run();
verifyGreaterThan(testCase,result.Metrics.PeakDeviationPercent,5);
verifyLessThan(testCase,result.Metrics.WorstRunDeviationP95Percent,5);
    function raw=acquire(actualCfg,~,input,~)
        calls=calls+1;
        raw=step_response(actualCfg,input,3,0);
        if calls==5
            active=find(double(input)>1000);
            raw.y(active(round(end/2)),1)=raw.y(active(round(end/2)),1)+.06;
        end
    end
end

function testExcessiveRunScatterFailsSharedRepeatabilityGate(testCase)
[cfg, protocol, dynamics] = fixture();
calls = 0;
observed = false;
analysis = RepeatabilityAnalysis(TwoToneRepeatabilityPolicy(1133,signals.ActuatorInput.lower_limit(cfg.actuators)), ...
    cfg, protocol, dynamics, @acquire);

verifyError(testCase, @() analysis.run(ResultObserver=@observe), 'SYSID:RepeatabilityCriticalFailure');
verifyEqual(testCase, calls, 5);
verifyTrue(testCase, observed);
diagnosticFigure = findall(groot, 'Type', 'figure', ...
    'Name', 'Repeatability: BOUNDED TWO-TONE');
assertNumElements(testCase, diagnosticFigure, 1);
medianResponse = findall(diagnosticFigure, 'Type', 'line', ...
    'DisplayName', 'Median response');
assertNumElements(testCase, medianResponse, 1);
verifyNumElements(testCase, medianResponse.YData, 5 * cfg.mcu.sampleRateHz);

    function rawRun = acquire(actualCfg, ~, input, ~)
        calls = calls + 1;
        rawRun = step_response(actualCfg, input, calls, .03);
    end
    function observe(result)
        observed = true;
        verifyEqual(testCase, height(result.Diagnostics.RunTable), 5);
        verifyEqual(testCase, numel(result.RawRuns), 5);
    end

end

function testRepeatabilityUsesFilteredPrimaryInsteadOfRawDiagnostic(testCase)
[cfg, protocol, dynamics] = fixture();
calls = 0;
analysis = RepeatabilityAnalysis(TwoToneRepeatabilityPolicy(1133,signals.ActuatorInput.lower_limit(cfg.actuators)), ...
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

function testEachPulseWaitsForStableRest(testCase)
[cfg, protocol, dynamics] = fixture();
restChecks = 0;
pulses = 0;
events = strings(0, 1);
guard = AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds,@acquire);
analysis = RepeatabilityAnalysis(TwoToneRepeatabilityPolicy(1133,signals.ActuatorInput.lower_limit(cfg.actuators)), ...
    cfg, protocol, dynamics, @(c, p, u, n) guard.acquire(c, p, u, n));
result = analysis.run();

verifyEqual(testCase, pulses, 5);
verifyEqual(testCase, restChecks, 6);
verifyEqual(testCase, numel(result.RawRuns), 5);
verifyEqual(testCase, guard.BaselineOutput, 1.6, 'AbsTol', eps);
verifyEqual(testCase, events, ["rest"; "pulse"; "rest"; "rest"; ...
    "pulse"; "rest"; "pulse"; "rest"; "pulse"; "rest"; "pulse"]);

    function rawRun = acquire(actualCfg, actualProtocol, input, runName)
        verifyEqual(testCase, actualCfg, cfg);
        verifyEqual(testCase, actualProtocol, protocol);
        verifyNotEmpty(testCase, runName);
        if all(double(input) == 1000)
            restChecks = restChecks + 1;
            events(end+1, 1) = "rest";
            verifyEqual(testCase, numel(input), 2*cfg.mcu.sampleRateHz);
            time = (0:numel(input)-1).' / cfg.mcu.sampleRateHz;
            pitch = 1.6*ones(size(time));
            if restChecks == 2
                pitch = pitch + .02*sin(2*pi*2*time);
            elseif restChecks == 3 || restChecks == 5
                pitch(:) = 1.55;
            end
            rawRun = struct('t', time*1e6, 'u', double(input(:)), ...
                'y', [pitch, pitch]);
            return
        end
        pulses = pulses + 1;
        events(end+1, 1) = "pulse";
        rawRun = step_response(actualCfg, input, pulses, .001);
        % An unsettled tail triggers another rest check, not an immediate abort.
        active = find(double(input) > 1000);
        rawRun.y(active(end)+1:end, :) = 1.55;
    end
end

function testRejectsCommandOutsideConfiguredPoweredRange(testCase)
[cfg, ~, dynamics] = fixture();
limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
for commandUs = [limits(1), limits(2)+1]
    policy = TwoToneRepeatabilityPolicy(commandUs,signals.ActuatorInput.lower_limit(cfg.actuators));
    verifyError(testCase, @() policy.active_input(cfg, (0:.02:1).', ...
        dynamics, cfg.mcu.sampleRateHz), 'Repeatability:InvalidCommandRange');
end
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
