function tests = test_identification_acquisition
tests = functiontests(localfunctions);
end

function setup(testCase)
state = rng;
visibility = get(groot, 'DefaultFigureVisible');
set(groot, 'DefaultFigureVisible', 'off');
testCase.addTeardown(@() rng(state));
testCase.addTeardown(@() set(groot, 'DefaultFigureVisible', visibility));
testCase.addTeardown(@() close('all'));
end

function testUsesDcMotorProfilesWithFilteredAndCenteredDatasets(testCase)
[cfg, protocol, selection, dynamics] = fixture();
path = checkpoint(testCase);
acquirer = AeropendulumIdentificationAcquirer(cfg, protocol, selection, dynamics, @response);
result = acquirer.run(path);
verifyEqual(testCase, numel(result.RawRuns), 15);
verifyEqual(testCase, result.Profile.PhaseDurationSeconds, 10);
verifyEqual(testCase, result.Profile.OutputChannelCount, 1);
verifyEqual(testCase, result.Profile.AbsoluteInputBounds, [1000 1161]);
verifyEqual(testCase, result.Test, result.Extrapolation);
verifyEqual(testCase, numel(result.Training.OutputData), 5);
verifyEqual(testCase, numel(result.Validation.OutputData), 5);
verifySubstring(testCase, result.DataSets(1).PlotTitle, 'APRBS');
verifySubstring(testCase, result.DataSets(2).PlotTitle, 'Chirp');
for index = 1:15
    run = result.RawRuns{index};
    verifyGreaterThanOrEqual(testCase, double(run.u), 1000*ones(size(run.u)));
    verifyLessThanOrEqual(testCase, double(run.u), 1161*ones(size(run.u)));
end
for index = 1:5
    run = result.RawRuns{index};
    verifyEqual(testCase, result.Training.InputData{index}, double(run.u)-1000);
    verifyEqual(testCase, result.Training.OutputData{index}, run.y(:, 1)-1.6, 'AbsTol', 1e-12);
    verifyGreaterThan(testCase, numel(unique(run.u)), 3);
end
verifyEqual(testCase, result.DataSets(1).InputSamples, result.Training.InputData);
verifyEqual(testCase, result.DataSets(1).OutputSamples, result.Training.OutputData);
verifyEqual(testCase, result.Coordinates.InputOffsetUs, 1000);
safeCfg = cfg;
safeCfg.actuators.upperLimit = 1161;
shared = IdentificationDataAcquirer(DcMotorIdentificationPolicy(), ...
    safeCfg, protocol, dynamics, @response);
reference = shared.run();
for dataset = 1:3
    verifyEqual(testCase, result.Profile.DataSets(dataset).InputCommands, ...
        reference.Profile.DataSets(dataset).InputCommands);
end
saved = load(path);
verifyEqual(testCase, saved.captures, result.RawRuns);
verifyEqual(testCase, saved.identification.Training, result.Training);
end

function testConfiguredCommandCeilingIsRespected(testCase)
[cfg, protocol, selection, dynamics] = fixture();
cfg.actuators.upperLimit = 1130;
acquirer = AeropendulumIdentificationAcquirer(cfg, protocol, selection, dynamics, @response);
result = acquirer.run(checkpoint(testCase));
verifyEqual(testCase, result.CommandLimits, [1000 1130]);
verifyLessThanOrEqual(testCase, max(cellfun(@(r) max(r.u), result.RawRuns)), 1130);
end

function testExcursionFailureSavesCaptureBeforeStopping(testCase)
[cfg, protocol, selection, dynamics] = fixture();
path = checkpoint(testCase);
calls = 0;
acquirer = AeropendulumIdentificationAcquirer(cfg, protocol, selection, dynamics, @unsafe_response);
verifyError(testCase, @() acquirer.run(path), 'AeropendulumIdentification:ExcursionExceeded');
verifyEqual(testCase, calls, 1);
saved = load(path);
verifyEqual(testCase, numel(saved.captures), 1);

    function run = unsafe_response(actualCfg, actualProtocol, input, runName)
        calls = calls+1;
        run = response(actualCfg, actualProtocol, input, runName);
        run.y(:, 1) = 0;
    end
end

function run = response(cfg, ~, input, ~)
pitch = 1.6-.0002*(double(input)-1000);
time = (0:numel(input)-1).'/cfg.mcu.sampleRateHz;
run = struct('t', time*1e6, 'u', double(input), ...
    'y', [pitch, 100*sin(13*time)]);
end

function path = checkpoint(testCase)
path = [tempname '.mat'];
marker = true;
save(path, 'marker');
testCase.addTeardown(@() delete(path));
end

function [cfg, protocol, selection, dynamics] = fixture()
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(root, 'sys_id', 'plants', 'aeropendulum', 'config.json'));
cfg.mcu.sampleRateHz = 100;
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
selection = struct('BaselineCommandUs', 1000, 'CommandUs', 1161, ...
    'MaximumExcursionFromHangingDegrees', 45);
dynamics = struct('Tau', .05, 'BandwidthHz', 2, 'YInitial', 1.6);
end
