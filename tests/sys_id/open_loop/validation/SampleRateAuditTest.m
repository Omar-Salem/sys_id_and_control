classdef SampleRateAuditTest < matlab.unittest.TestCase
    methods (TestMethodSetup)
        function prepareEnvironment(testCase)
        setup_sys_id_paths;
        testCase.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture( ...
            fileparts(which('setup_sys_id_paths'))));
        end
    end

    methods (Test)
        function usesNegativeGainSopdtRiseInsteadOfDecayEnvelope(testCase)
        cfg = config.ProjectConfig.build_cfg('sys_id/plants/aeropendulum/config.json');
        model = idproc('P2DU');
        model.Kp = -.003;
        model.Tw = .125;
        model.Zeta = .18;
        model.Td = .12;
        dynamics = struct('Model', model, 'Tau', model.Tw / model.Zeta, ...
            'InputDelay', model.Td, 'BandwidthHz', bandwidth(model) / (2*pi));
        audit = SampleRateAudit(cfg, dynamics);
        result = [];
        captured = evalc('result = audit.run();');
        response = stepinfo(tf(model));

        testCase.verifyTrue(result.Passed, captured);
        testCase.verifyEqual(result.Metrics.RiseTimeSeconds, response.RiseTime);
        testCase.verifyLessThan(result.Metrics.RiseTimeSeconds, .2 * log(9) * dynamics.Tau);
        testCase.verifyEqual(result.Metrics.RiseSamples, ...
            response.RiseTime * cfg.mcu.sampleRateHz, 'AbsTol', 1e-12);
        testCase.verifySubstring(captured, 'Fitted 10-90 rise time');
        testCase.verifyFalse(contains(captured, 'FOPDT'));
        end

        function preservesFopdtMetricsAndExposesFittedModel(testCase)
        cfg = config.ProjectConfig.build_cfg('sys_id/plants/dc_motor/config.json');
        sampleTime = 1 / cfg.mcu.sampleRateHz;
        t = (0:sampleTime:2.5).';
        stepStart = 1;
        gain = .25;
        tau = .1;
        delay = .04;
        output = 20 + gain * 10 * (1 - exp(-max(t - stepStart - delay, 0) / tau));
        fitter = FopdtStepResponseFitter();
        dynamics = fitter.run(struct('t', t * 1e6, 'y', output), ...
            10, stepStart, 1.5, sampleTime);
        audit = SampleRateAudit(cfg, dynamics);
        result = [];
        captured = evalc('result = audit.run();');

        testCase.verifyClass(dynamics.Model, 'tf');
        testCase.verifyEqual(dcgain(dynamics.Model), dynamics.Gain, 'AbsTol', 1e-12);
        testCase.verifyEqual(dynamics.Model.InputDelay, dynamics.InputDelay);
        testCase.verifyTrue(result.Passed, captured);
        testCase.verifyEqual(result.Metrics.RiseTimeSeconds, log(9) * dynamics.Tau, ...
            'RelTol', .01);
        testCase.verifyEqual(result.Metrics.MinimumSampleRateHz, 3 / dynamics.Tau, ...
            'RelTol', 1e-12);
        end

        function rejectsFastOscillationDespiteWellResolvedDecay(testCase)
        cfg = config.ProjectConfig.build_cfg('sys_id/plants/aeropendulum/config.json');
        cfg.mcu.sampleRateHz = 50;
        naturalFrequency = 100;
        dampingRatio = .01;
        model = tf(-naturalFrequency^2, ...
            [1 2*dampingRatio*naturalFrequency naturalFrequency^2]);
        dynamics = struct('Model', model, 'Tau', 1/(dampingRatio*naturalFrequency), ...
            'InputDelay', 0, 'BandwidthHz', bandwidth(model) / (2*pi));
        testCase.verifyGreaterThan(dynamics.Tau * cfg.mcu.sampleRateHz, 3);
        response = stepinfo(model);
        testCase.verifyLessThan(response.RiseTime * cfg.mcu.sampleRateHz, 3);
        audit = SampleRateAudit(cfg, dynamics);
        testCase.verifyError(@() audit.run(), 'SampleRate:ChecksFailed');
        end
    end
end
