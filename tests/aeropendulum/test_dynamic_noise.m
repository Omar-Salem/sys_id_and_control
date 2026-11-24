function tests = test_dynamic_noise
tests = functiontests(localfunctions);
end

function testDedicatedTrialsUseFilteredOutputAndBandwidthDerivedDuration(testCase)
[cfg, dynamics] = fixture();
policy=AeropendulumRepeatabilityPolicy(1100,dynamics.StepCommand,1000);
calls = 0;
result = NoiseProfileAnalysis.acquire_dynamic(cfg, struct(), dynamics, @acquire, policy);
verifyEqual(testCase, calls, 3);
verifyGreaterThanOrEqual(testCase,min(result.AppliedInput(result.ActiveIndices)),1100);
verifyEqual(testCase, numel(result.RawRuns), 3);
verifyGreaterThanOrEqual(testCase, size(result.OutputMatrix, 1)/cfg.mcu.sampleRateHz, ...
    cfg.validation.noiseProfile.dynamic.minimumCycles/(.25*dynamics.BandwidthHz));
verifyLessThan(testCase, result.Metrics.NoiseRatio, cfg.validation.noiseProfile.dynamic.maximumNoiseToResponseSpanRatio);
for index = 1:3
    verifyEqual(testCase, result.OutputMatrix(:,index), result.RawRuns{index}.y(result.ActiveIndices,1));
end
slower = dynamics;
slower.BandwidthHz = dynamics.BandwidthHz/2;
longer = NoiseProfileAnalysis.acquire_dynamic(cfg, struct(), slower, @acquire, policy);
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

function testValidationExcitationUsesMeasuredEnvelopeAboveDiscoveryStep(testCase)
[cfg,dynamics]=fixture();
map=struct('ReferenceStable',true,'Targets',table([10;25;40;50], ...
    [1110;1125;1140;1150],'VariableNames',{'TargetFromHangingDegrees','AscendingCommandUs'}));
coverage=AeropendulumIdentificationPolicy(map,cfg.safeStep.maximumExcursionFromHangingDegrees);
bounds=coverage.operating_envelope_limits(cfg,dynamics);
policy=AeropendulumRepeatabilityPolicy(bounds(1),bounds(2),1000);
noise=NoiseProfileAnalysis.acquire_dynamic(cfg,struct(),dynamics,@acquire,policy);
plan=RepeatabilityAnalysis(policy,cfg,struct(),dynamics,@acquire).plan();
verifyEqual(testCase,min(noise.AppliedInput(noise.ActiveIndices)),1110);
verifyEqual(testCase,max(noise.AppliedInput),1140);
verifyEqual(testCase,max(plan.ActiveInput),1140);
verifyGreaterThan(testCase,double(max(plan.ActiveInput)),dynamics.StepCommand);
    function raw=acquire(actualCfg,~,input,~)
        raw=struct('t',(0:numel(input)-1)'/actualCfg.mcu.sampleRateHz*1e6, ...
            'u',double(input),'y',1.6-.001*(double(input)-1000));
    end
end

function testInvalidOperationalMeasurementStopsNoiseAcquisition(testCase)
[cfg, dynamics] = fixture();
policy=AeropendulumRepeatabilityPolicy(1100,dynamics.StepCommand,1000);
verifyError(testCase, @() NoiseProfileAnalysis.acquire_dynamic( ...
    cfg, struct(), dynamics, @acquire, AeropendulumRepeatabilityPolicy(1100,dynamics.StepCommand,1000)), 'SYSID:NonFiniteRunValues');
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
