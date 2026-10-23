function tests = test_identification_acquisition
tests = functiontests(localfunctions);
end

function testMeasuredDecayTimeSizesAllCapturesAndIsSaved(testCase)
[cfg, protocol, selection] = fixture();
firstPath = checkpoint(testCase);
secondPath = checkpoint(testCase);
calls = 0;
first = AeropendulumIdentificationAcquirer(cfg, protocol, selection, dynamics(.25), @acquire);
second = AeropendulumIdentificationAcquirer(cfg, protocol, selection, dynamics(.5), @acquire);
firstResult = first.run(firstPath);
secondResult = second.run(secondPath);
verifyEqual(testCase, calls, 18);
verifyEqual(testCase, firstResult.Profile.PulseSampleCounts, [100 75 50]);
verifyEqual(testCase, firstResult.Profile.RestSampleCount, 100);
verifyEqual(testCase, cellfun(@(run) numel(run.t), firstResult.RawRuns), ...
    repmat(firstResult.Profile.PulseSampleCounts + 2*firstResult.Profile.RestSampleCount, 3, 1));
verifyEqual(testCase, secondResult.Profile.PulseSampleCounts, 2*firstResult.Profile.PulseSampleCounts);
verifyEqual(testCase, secondResult.Profile.RestSampleCount, 2*firstResult.Profile.RestSampleCount);
verifyEqual(testCase, cellfun(@(run) numel(run.t), secondResult.RawRuns), ...
    2*cellfun(@(run) numel(run.t), firstResult.RawRuns));
verifyEqual(testCase, firstResult.Commands, [1056; 1105; 1161]);
verifyEqual(testCase, firstResult.Profile.TimingBasis, ...
    "Measured passive free-decay amplitude time constant");
saved = load(firstPath, 'profile', 'commands', 'captures');
verifyEqual(testCase, saved.profile, firstResult.Profile);
verifyEqual(testCase, saved.commands, firstResult.Commands);
verifyEqual(testCase, size(saved.captures), [3 3]);
verifyEqual(testCase, numel(firstResult.Training.OutputData), 3);
verifyLessThan(testCase, min(firstResult.Coverage.TrainingAngleRangeRadians), 0);
for index = 1:numel(firstResult.RawRuns)
    input = firstResult.RawRuns{index}.u;
    count = firstResult.Profile.RestSampleCount;
    verifyEqual(testCase, input(1:count), 1000*ones(count, 1));
    verifyEqual(testCase, input(end-count+1:end), 1000*ones(count, 1));
end

    function rawRun = acquire(actualCfg, actualProtocol, input, runName)
        calls = calls+1;
        verifyEqual(testCase, actualCfg, cfg);
        verifyEqual(testCase, actualProtocol, protocol);
        verifyNotEmpty(testCase, runName);
        verifyGreaterThanOrEqual(testCase, double(input), 1000*ones(size(input)));
        verifyLessThanOrEqual(testCase, double(input), 1161*ones(size(input)));
        rawRun = response(actualCfg, actualProtocol, input, runName);
    end
end

function testConfiguredCommandCeilingIsRespected(testCase)
[cfg, protocol, selection] = fixture();
cfg.actuators.upperLimit = 1130;
acquirer = AeropendulumIdentificationAcquirer(cfg, protocol, selection, dynamics(.25), @response);
result = acquirer.run(checkpoint(testCase));
verifyEqual(testCase, result.Commands, [1046; 1085; 1130]);
verifyEqual(testCase, result.CommandLimits, [1000 1130]);
verifyLessThanOrEqual(testCase, max(cellfun(@(run) max(run.u), result.RawRuns), [], 'all'), 1130);
end

function testMovingRestStopsAcquisitionAfterSavingCapture(testCase)
[cfg, protocol, selection] = fixture();
path = checkpoint(testCase);
calls = 0;
acquirer = AeropendulumIdentificationAcquirer(cfg, protocol, selection, dynamics(.25), @acquire);
verifyError(testCase, @() acquirer.run(path), 'AeropendulumIdentification:NotAtRest');
verifyEqual(testCase, calls, 1);
saved = load(path, 'captures', 'profile');
verifyNotEmpty(testCase, saved.captures{1, 1});
verifyTrue(testCase, all(cellfun(@isempty, saved.captures(2:end))));

    function rawRun = acquire(actualCfg, actualProtocol, input, runName)
        calls = calls+1;
        rawRun = response(actualCfg, actualProtocol, input, runName);
        count = find(input > 1000, 1)-1;
        rawRun.y(1:count, :) = repmat(1.6+linspace(0, deg2rad(2), count).', 1, 2);
    end
end

function testExcessiveExcursionIsSavedAndRejected(testCase)
[cfg, protocol, selection] = fixture();
path = checkpoint(testCase);
acquirer = AeropendulumIdentificationAcquirer(cfg, protocol, selection, dynamics(.25), @acquire);
verifyError(testCase, @() acquirer.run(path), 'AeropendulumIdentification:ExcursionExceeded');
saved = load(path, 'captures');
verifyNotEmpty(testCase, saved.captures{1, 1});
verifyTrue(testCase, all(cellfun(@isempty, saved.captures(2:end))));

    function rawRun = acquire(actualCfg, actualProtocol, input, runName)
        rawRun = response(actualCfg, actualProtocol, input, runName);
        rawRun.y(input > 1000, :) = 1.6-pi/3;
    end
end

function testUndersampledMeasuredDynamicsRejectBeforeAcquisition(testCase)
[cfg, protocol, selection] = fixture();
acquirer = AeropendulumIdentificationAcquirer(cfg, protocol, selection, dynamics(.01), @unexpected_acquisition);
verifyError(testCase, @() acquirer.run(checkpoint(testCase)), 'Identification:TauUnderSampled');
end

function testQuantizedCommandRangeMustProvideThreeLevels(testCase)
[cfg, protocol, selection] = fixture();
cfg.actuators.upperLimit = 1002;
acquirer = AeropendulumIdentificationAcquirer(cfg, protocol, selection, dynamics(.25), @unexpected_acquisition);
verifyError(testCase, @() acquirer.run(checkpoint(testCase)), 'AeropendulumIdentification:InvalidCommands');
end

function testSlowPulsesAreRejectedWhenFrequencyExcitationIsInsufficient(testCase)
[cfg, protocol, selection] = fixture();
passive = struct('naturalFrequencyRadPerSecond', 8);
acquirer = AeropendulumIdentificationAcquirer(cfg, protocol, selection, dynamics(3.125), @dynamic_response);
identification = acquirer.run(checkpoint(testCase));
analysis = AeropendulumDataRichnessAnalysis();
richness = analysis.run(identification, passive);
verifyFalse(testCase, richness.Passed);
verifyFalse(testCase, any(richness.CheckTable.FrequencyPassed));
end

function value = dynamics(tau)
value = struct('Tau', tau, 'PassiveDynamics', struct('naturalFrequencyRadPerSecond', 8));
end

function rawRun = dynamic_response(cfg, protocol, input, runName)
rawRun = response(cfg, protocol, input, runName);
pitch = 1.6-.0002*filter(.08, [1 -.92], double(input)-1000);
rawRun.y = [pitch pitch];
end

function rawRun = response(cfg, ~, input, ~)
pitch = 1.6-.0002*(double(input)-1000);
rawRun = struct('t', (0:numel(input)-1).'*1e6/cfg.mcu.sampleRateHz, ...
    'u', double(input), 'y', [pitch pitch]);
end

function rawRun = unexpected_acquisition(~, ~, ~, ~)
rawRun = struct(); %#ok<NASGU>
error('Test:UnexpectedAcquisition', 'Hardware acquisition must not be attempted.');
end

function path = checkpoint(testCase)
path = [tempname, '.mat'];
marker = true;
save(path, 'marker');
testCase.addTeardown(@() delete(path));
end

function [cfg, protocol, selection] = fixture()
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
fullCfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'aeropendulum', 'config.json'));
cfg = struct('mcu', fullCfg.mcu, 'actuators', fullCfg.actuators, ...
    'outputs', fullCfg.outputs, 'validation', fullCfg.validation);
cfg.mcu.sampleRateHz = 100;
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
selection = struct('BaselineCommandUs', 1000, 'CommandUs', 1161, ...
    'MaximumExcursionFromHangingDegrees', 45);
end
