classdef LinearControllerRobustnessCheckerTest < matlab.unittest.TestCase
    methods (Test)
        function nativeFeedbackPreservesContinuousAndDelayedDiscreteMetrics(testCase)
        analyzer = controller_design.robustness.LinearRobustnessAnalyzer();
        loops = {tf(2, [1 2 1]), tf(0.1, [1 -0.8], 0.01, 'InputDelay', 3)};
        frequency = logspace(-2, 1, 50).';
        weight = tf(0.3);
        envelope = 0.3*ones(numel(frequency), 1);
        for index = 1:numel(loops)
            loop = loops{index};
            metrics = analyzer.loop_metrics(loop);
            expectedSensitivity = feedback(1, ss(loop));
            expectedClosedLoop = feedback(ss(loop), 1);
            if loop.Ts > 0
                expectedClosedLoop = absorbDelay(expectedClosedLoop);
                expectedSensitivity = absorbDelay(expectedSensitivity);
            end
            testCase.verifyEqual(metrics.closedLoopStable, isstable(expectedClosedLoop));
            testCase.verifyEqual(metrics.sensitivityPeak, norm(expectedSensitivity, inf), ...
                'AbsTol', 1e-10);

            loopResponse = reshape(freqresp(loop, frequency), [], 1);
            expectedIndex = envelope .* abs(loopResponse ./ (1 + loopResponse));
            result = analyzer.evaluate_multiplicative_uncertainty(loop, ...
                struct('FrequencyRadPerSecond', frequency, 'RelativeErrorEnvelope', envelope, 'UncertaintyWeight', weight));
            testCase.verifyEqual(result.robustStabilityIndex, expectedIndex, 'AbsTol', 1e-10);
            [expectedWorst, expectedFrequency] = getPeakGain(weight*expectedClosedLoop, ...
                1e-6, frequency([1 end]));
            testCase.verifyEqual(result.worstCaseIndex, expectedWorst, 'AbsTol', 1e-10);
            testCase.verifyEqual(result.worstCaseFrequencyRadPerSecond, expectedFrequency);
            testCase.verifyEqual(result.isRobustlyStable, expectedWorst < 1);
        end
        end

        function uncertaintyPeakBetweenDiagnosticSamplesRejectsController(testCase)
        analyzer = controller_design.robustness.LinearRobustnessAnalyzer();
        % Complementary sensitivity has a narrow resonance near 10 rad/s.
        loop = tf(100, [1 0.02 0]);
        uncertainty = struct('FrequencyRadPerSecond', [1; 100], ...
            'RelativeErrorEnvelope', [0.1; 0.1], 'UncertaintyWeight', tf(0.1));
        result = analyzer.evaluate_multiplicative_uncertainty(loop, uncertainty);
        testCase.verifyLessThan(max(result.robustStabilityIndex), 1);
        testCase.verifyGreaterThan(result.worstCaseIndex, 40);
        testCase.verifyEqual(result.worstCaseFrequencyRadPerSecond, 10, 'AbsTol', 0.01);
        testCase.verifyFalse(result.isRobustlyStable);
        end

        function feedthroughCheckUsesCompleteDiscreteResponse(testCase)
        analyzer = controller_design.robustness.LinearRobustnessAnalyzer();
        requirements = struct("directFeedthroughTolerance", 1e-9);
        delayed = tf([0.0271407 0], [1 -0.8973], 1/300, 'InputDelay', 2);
        models = {delayed, absorbDelay(ss(delayed)), ...
            tf(1, 1, 0.01, 'InputDelay', 2), ...
            ss(0.5, 1, 1, 1, 0.01, 'OutputDelay', 2), ...
            ss(0.5, 1, 1, 0, 0.01), tf(1, 1, 0.01)};
        for index = 1:numel(models)
            [actual, diagnostics] = analyzer.has_direct_feedthrough(models{index}, requirements);
            testCase.verifyEqual(actual, index == numel(models));
            identification = model_fitting.ModelFitMetrics.direct_feedthrough_diagnostics( ...
                models{index}, requirements.directFeedthroughTolerance);
            testCase.verifyEqual(actual, identification.HasSameSampleFeedthrough);
            if index == 1
                testCase.verifyEqual(diagnostics.RawDirectFeedthroughMagnitude, 0.0271407, ...
                    'AbsTol', 1e-12);
                testCase.verifyEqual(diagnostics.EffectiveDirectFeedthroughMagnitude, 0);
            end
        end
        % Existing continuous-time use remains supported.
        testCase.verifyFalse(analyzer.has_direct_feedthrough(tf(1, [1 1]), requirements));
        testCase.verifyTrue(analyzer.has_direct_feedthrough(tf(1), requirements));
        end

        function mixedDelayedAndImmediatePathsStillRejectFeedthrough(testCase)
        analyzer = controller_design.robustness.LinearRobustnessAnalyzer();
        requirements = struct("directFeedthroughTolerance", 1e-9);
        plant = ss([], [], [], eye(2), 0.01, 'InputDelay', [1; 0]);
        testCase.verifyTrue(analyzer.has_direct_feedthrough(plant, requirements));
        delayed = ss([], [], [], eye(2), 0.01, 'InputDelay', [1; 2]);
        testCase.verifyFalse(analyzer.has_direct_feedthrough(delayed, requirements));
        end

        function delayedPlantPassesControllerCausalityScreen(testCase)
        plant = tf([0.0271407 0], [1 -0.8973], 1/300, 'InputDelay', 2);
        controller = struct('Plant', plant, 'PidController', tf(0.1, 1, 1/300), ...
            'Loop', ss(0.1 * plant));
        requirements = struct('minimumGainMarginDb', -Inf, ...
            'minimumPhaseMarginDeg', -Inf, 'maximumSensitivityPeak', Inf, ...
            'diskGainMarginDb', -Inf, 'diskPhaseMarginDeg', -Inf, ...
            'directFeedthroughTolerance', 1e-9);
        uncertainty = struct('FamilyBestCandidates', struct('name', "delayed", 'model', plant), ...
            'FrequencyRadPerSecond', [0.1; 1; 10], 'RelativeErrorEnvelope', zeros(3, 1), 'UncertaintyWeight', tf(0));
        checker = controller_design.robustness.LinearControllerRobustnessChecker();
        result = checker.run(controller, requirements, uncertainty);
        testCase.verifyTrue(result.PlantDelayCheck.Passed);
        testCase.verifyFalse(result.PlantHasDirectFeedthrough);
        testCase.verifyTrue(result.ControllerIsRobust);
        testCase.verifySubstring(result.PlantDelayCheck.Context, "effective Dmax 0;");
        end

        function failingModelFamilyRejectsController(testCase)
        nominalPlant = tf(1, [1 1]);
        pidController = tf(0.1);
        controller = struct( ...
            "Plant", nominalPlant, ...
            "PidController", pidController, ...
            "Loop", series(pidController, nominalPlant));
        requirements = struct( ...
            "minimumGainMarginDb", -Inf, ...
            "minimumPhaseMarginDeg", -Inf, ...
            "maximumSensitivityPeak", Inf, ...
            "diskGainMarginDb", -Inf, ...
            "diskPhaseMarginDeg", -Inf, ...
            "directFeedthroughTolerance", 1.0e-9);
        modelUncertainty = struct( ...
            "FamilyBestCandidates", struct( ...
                "name", "unstable family", ...
                "model", tf(1, [1 -2])), ...
            "FrequencyRadPerSecond", [0.1; 1; 10], ...
            "RelativeErrorEnvelope", zeros(3, 1), "UncertaintyWeight", tf(0));

        checker = ...
            controller_design.robustness.LinearControllerRobustnessChecker();
        result = checker.run(controller, requirements, modelUncertainty);

        testCase.verifyFalse(result.ModelFamilyCheck.Passed);
        testCase.verifyFalse(result.ControllerIsRobust);
        end
    end
end
