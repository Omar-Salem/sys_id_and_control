function tests = test_dynamic_noise
tests = functiontests(localfunctions);
end

function testDedicatedTrialsUseFilteredOutputAndBandwidthDerivedDuration(testCase)
[cfg, dynamics] = fixture();
calls = 0;
result = AeropendulumDynamicNoiseAcquisition.run(cfg, struct(), dynamics, @acquire);
verifyEqual(testCase, calls, 3);
verifyEqual(testCase, numel(result.RawRuns), 3);
verifyGreaterThanOrEqual(testCase, size(result.OutputMatrix, 1)/cfg.mcu.sampleRateHz, ...
    cfg.validation.noiseProfile.dynamic.minimumCycles/(.25*dynamics.BandwidthHz));
verifyLessThan(testCase, result.Metrics.NoiseRatio, .01);
for index = 1:3
    verifyEqual(testCase, result.OutputMatrix(:,index), result.RawRuns{index}.y(result.ActiveIndices,1));
end
slower = dynamics;
slower.BandwidthHz = dynamics.BandwidthHz/2;
longer = AeropendulumDynamicNoiseAcquisition.run(cfg, struct(), slower, @acquire);
verifyEqual(testCase, size(longer.OutputMatrix,1), 2*size(result.OutputMatrix,1));

    function raw = acquire(actualCfg, ~, input, name)
        calls = calls+1;
        verifyTrue(testCase, contains(name, 'dynamic noise trial'));
        verifyGreaterThanOrEqual(testCase, min(input), 1000);
        verifyLessThanOrEqual(testCase, max(input), dynamics.StepCommand);
        verifyEqual(testCase, input([1 end]), cast([1000;1000], 'like', input));
        t = (0:numel(input)-1).'/actualCfg.mcu.sampleRateHz;
        filtered = 1.57-.004*(double(input)-1000)+.001*calls;
        diagnostic = filtered+.5*sin(2*pi*17*t);
        raw = struct('t',t*1e6,'u',double(input),'y',[filtered,diagnostic]);
    end
end

function testInvalidOperationalMeasurementStopsNoiseAcquisition(testCase)
[cfg, dynamics] = fixture();
verifyError(testCase, @() AeropendulumDynamicNoiseAcquisition.run( ...
    cfg, struct(), dynamics, @acquire), 'SYSID:NonFiniteRunValues');
    function raw = acquire(~, ~, input, ~)
        raw = struct('t',(0:numel(input)-1).','u',double(input),'y',nan(numel(input),2));
    end
end

function [cfg, dynamics] = fixture()
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz = 50;
cfg.validation.noiseProfile.dynamic.runCount = 3;
cfg.validation.noiseProfile.dynamic.minimumCycles = 1;
dynamics = struct('BandwidthHz',2,'SettlingTime',.2,'StepCommand',1133);
end
