function tests = test_rest_guard
tests = functiontests(localfunctions);
end

function testBaselineIsCapturedOnlyFromFirstStableWindow(testCase)
[cfg, protocol] = fixture();
calls = 0;
guard = AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds,@acquire);
baseline = guard.wait(cfg, protocol);

verifyEqual(testCase, calls, 2);
verifyEqual(testCase, baseline, 1.6, 'AbsTol', 1e-12);
verifyEqual(testCase, guard.BaselineOutput, baseline);

    function rawRun = acquire(actualCfg, actualProtocol, input, runName)
        calls = calls + 1;
        verifyTrue(testCase, isnan(guard.BaselineOutput));
        verifyEqual(testCase, actualCfg, cfg);
        verifyEqual(testCase, actualProtocol, protocol);
        verifyNotEmpty(testCase, runName);
        verify_motor_off(testCase, cfg, input);
        pitch = 1.6 * ones(size(input));
        if calls == 1
            pitch = pitch + .03 * sin((1:numel(input)).');
        end
        rawRun = response(cfg, input, pitch, pitch);
    end
end

function testStableDisplacementRefreshesBaselineWithoutRetrying(testCase)
[cfg, protocol] = fixture();
calls = 0;
guard = AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds,@acquire);
guard.wait(cfg, protocol);
baseline = guard.wait(cfg, protocol);

verifyEqual(testCase, calls, 2);
verifyEqual(testCase, baseline, 1.5, 'AbsTol', 1e-12);
verifyEqual(testCase, guard.BaselineOutput, 1.5, 'AbsTol', 1e-12);
verifyEqual(testCase, guard.BaselineNoiseSigma, 0);

    function rawRun = acquire(~, ~, input, ~)
        calls = calls + 1;
        verify_motor_off(testCase, cfg, input);
        levels = [1.6, 1.5];
        pitch = levels(calls) * ones(size(input));
        rawRun = response(cfg, input, pitch, pitch);
    end
end

function testOscillationThroughBaselineDoesNotPassRestCheck(testCase)
[cfg, protocol] = fixture();
calls = 0;
guard = AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds,@acquire);
guard.wait(cfg, protocol);
guard.wait(cfg, protocol);
verifyEqual(testCase, calls, 3);

    function rawRun = acquire(~, ~, input, ~)
        calls = calls + 1;
        pitch = 1.6 * ones(size(input));
        if calls == 2
            pitch = pitch + .02 * repmat([-1; 1], numel(input)/2, 1);
            verifyEqual(testCase, median(pitch), guard.BaselineOutput);
        end
        rawRun = response(cfg, input, pitch, pitch);
    end
end

function testUsesFilteredPrimaryRatherThanRawDiagnostic(testCase)
[cfg, protocol] = fixture();
calls = 0;
guard = AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds,@acquire);
guard.wait(cfg, protocol);
verifyEqual(testCase, calls, 2);
verifyEqual(testCase, guard.BaselineOutput, 1.6, 'AbsTol', 1e-12);

    function rawRun = acquire(~, ~, input, ~)
        calls = calls + 1;
        stable = 1.6 * ones(size(input));
        moving = stable + .03 * sin((1:numel(input)).');
        if calls == 1
            rawRun = response(cfg, input, moving, stable);
        else
            rawRun = response(cfg, input, stable, moving);
        end
    end
end

function testTimeoutKeepsMotorOffAndDoesNotApplyRequestedInput(testCase)
[cfg, protocol] = fixture();
cfg.validation.movementDiscovery.maximumRestWaitSeconds = 5;
calls = 0;
guard = AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds,@acquire);
poweredInput = 1133 * ones(10, 1);

verifyError(testCase, @() guard.acquire(cfg, protocol, poweredInput, "step"), ...
    'AeropendulumBaselineGuard:Timeout');
verifyEqual(testCase, calls, 2);
verifyTrue(testCase, isnan(guard.BaselineOutput));

    function rawRun = acquire(~, ~, input, ~)
        calls = calls + 1;
        verify_motor_off(testCase, cfg, input);
        pitch = 1.6 + .03 * sin((1:numel(input)).');
        rawRun = response(cfg, input, pitch, pitch);
    end
end

function testRestBudgetIncludesAcquisitionOverhead(testCase)
[cfg, protocol] = fixture();
cfg.validation.movementDiscovery.maximumRestWaitSeconds = 4;
calls = 0;
guard = AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds,@acquire);
verifyError(testCase, @() guard.wait(cfg, protocol), 'AeropendulumBaselineGuard:Timeout');
verifyEqual(testCase, calls, 1);
verifyTrue(testCase, isnan(guard.BaselineOutput));

    function rawRun = acquire(~, ~, input, ~)
        calls = calls + 1;
        verify_motor_off(testCase, cfg, input);
        pause(4.05); % Model connection/transfer overhead exceeding the whole budget.
        pitch = 1.6 * ones(size(input));
        rawRun = response(cfg, input, pitch, pitch);
    end
end

function testRetryReportsFilteredFailureReason(testCase)
[cfg, protocol] = fixture();
calls = 0;
guard = AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds,@acquire);
guard.wait(cfg, protocol);
text = evalc('guard.wait(cfg, protocol);');
verifyTrue(testCase, contains(text, 'span'));
verifyTrue(testCase, contains(text, 'Stable=0'));
verifyFalse(testCase, contains(text, 'baseline offset'));
verifyTrue(testCase, contains(text, '° ('));
verifyTrue(testCase, contains(text, 'rad)'));

    function rawRun = acquire(~, ~, input, ~)
        calls = calls + 1;
        pitch = 1.6 * ones(size(input));
        if calls == 2
            pitch = pitch + .03 * sin((1:numel(input)).');
        end
        rawRun = response(cfg, input, pitch, pitch);
    end
end

function testPoweredAcquisitionStartsOnlyAfterRestPasses(testCase)
[cfg, protocol] = fixture();
calls = 0;
poweredInput = 1133 * ones(10, 1);
guard = AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds,@acquire);
result = guard.acquire(cfg, protocol, poweredInput, "bounded step");
verifyEqual(testCase, calls, 3);
verifyEqual(testCase, result.u, poweredInput);

    function rawRun = acquire(actualCfg, actualProtocol, input, runName)
        calls = calls + 1;
        verifyEqual(testCase, actualCfg, cfg);
        verifyEqual(testCase, actualProtocol, protocol);
        pitch = 1.6 * ones(size(input));
        if calls <= 2
            verify_motor_off(testCase, cfg, input);
            if calls == 1
                pitch = pitch + .03 * sin((1:numel(input)).');
            end
        else
            verifyEqual(testCase, input, poweredInput);
            verifyEqual(testCase, runName, "bounded step");
            verifyEqual(testCase, guard.BaselineOutput, 1.6, 'AbsTol', 1e-12);
        end
        rawRun = response(cfg, input, pitch, pitch);
    end
end

function testNonfinitePrimaryCannotEstablishBaseline(testCase)
[cfg, protocol] = fixture();
guard = AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees),cfg.validation.movementDiscovery.maximumRestWaitSeconds,@(~, ~, input, ~) ...
    response(cfg, input, NaN(size(input)), zeros(size(input))));
verifyError(testCase, @() guard.wait(cfg, protocol), 'MATLAB:expectedFinite');
verifyTrue(testCase, isnan(guard.BaselineOutput));
end

function verify_motor_off(testCase, cfg, input)
verifyEqual(testCase, numel(input), 2 * cfg.mcu.sampleRateHz);
verifyEqual(testCase, double(input), ...
    signals.ActuatorInput.lower_limit(cfg.actuators) * ones(size(input)));
end

function rawRun = response(cfg, input, primary, diagnostic)
rawRun = struct('t', (0:numel(input)-1).' * 1e6/cfg.mcu.sampleRateHz, ...
    'u', double(input(:)), 'y', [primary, diagnostic]);
end

function [cfg, protocol] = fixture()
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'aeropendulum', 'config.json'));
cfg.mcu.sampleRateHz = 100;
cfg.validation.movementDiscovery.maximumRestWaitSeconds = 6;
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
end
