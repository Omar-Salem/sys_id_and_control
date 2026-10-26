function tests = test_ringdown_acquisition
tests = functiontests(localfunctions);
end

function testCapturesBeforeAnalyzingAndRetainsFullRun(testCase)
cfg = config.ProjectConfig.build_cfg(fullfile(fileparts(which('setup_sys_id_paths')), ...
    'sys_id', 'plants', 'aeropendulum', 'config.json'));
cfg.identification.ringdown.maximumCaptureDurationSeconds = 20;
artifact = string(tempname) + ".mat";
save(artifact, 'cfg');
visibility = get(groot, 'DefaultFigureVisible');
set(groot, 'DefaultFigureVisible', 'off');
cleanup = onCleanup(@() clean_up(artifact, visibility));
calls = 0;
acquisition = AeropendulumRingdownAcquisition(cfg, struct(), artifact, @capture);
[rawRun, result] = acquisition.run();
verifyEqual(testCase, calls, 1);
verifyEqual(testCase, numel(rawRun.t), 20*cfg.mcu.sampleRateHz);
verifyEqual(testCase, result.gravityGainEstimate, 64, 'RelTol', .05);
saved = load(artifact);
verifyEqual(testCase, saved.rawRun, rawRun);
verifyLessThan(testCase, numel(saved.rawCheckpoint.t), numel(rawRun.t));

    function run = capture(actualCfg, ~, commands, ~)
        calls = calls+1;
        verifyEqual(testCase, unique(double(commands)), 1000);
        existing = load(artifact);
        verifyFalse(testCase, any(strcmp(fieldnames(existing), 'rawCheckpoint')));
        t = (0:size(commands, 1)-1).'/actualCfg.mcu.sampleRateHz;
        frequency = 8;
        zeta = .04;
        y = 1.6+.15*exp(-zeta*frequency*t).*cos(frequency*sqrt(1-zeta^2)*t);
        run = struct('t', t*1e6, 'u', double(commands), 'y', [y y]);
    end
end

function testNonconvergentCaptureIsSaved(testCase)
cfg = config.ProjectConfig.build_cfg(fullfile(fileparts(which('setup_sys_id_paths')), ...
    'sys_id', 'plants', 'aeropendulum', 'config.json'));
cfg.identification.ringdown.maximumCaptureDurationSeconds = 4;
artifact = string(tempname) + ".mat";
save(artifact, 'cfg');
visibility = get(groot, 'DefaultFigureVisible');
cleanup = onCleanup(@() clean_up(artifact, visibility));
acquisition = AeropendulumRingdownAcquisition(cfg, struct(), artifact, @capture);
verifyError(testCase, @() acquisition.run(), 'AeropendulumRingdown:NotConverged');
saved = load(artifact);
verifyEqual(testCase, numel(saved.rawRun.t), 4*cfg.mcu.sampleRateHz);

    function run = capture(actualCfg, ~, commands, ~)
        t = (0:size(commands, 1)-1).'/actualCfg.mcu.sampleRateHz;
        y = 1.6*ones(size(t));
        run = struct('t', t*1e6, 'u', double(commands), 'y', [y y]);
    end
end

function clean_up(artifact, visibility)
delete(artifact);
close all;
set(groot, 'DefaultFigureVisible', visibility);
end
