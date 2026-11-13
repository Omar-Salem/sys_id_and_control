classdef SimulationErrorDiagnosticsTest < matlab.unittest.TestCase
    methods (Test)
        function initialStateSensitivityAndContinuousTrajectory(testCase)
        rng(41);
        model = ss(0.98, 0.1, 1, 0, 0.01);
        input = randn(600, 1);
        time = (0:599).' * 0.01;
        output = lsim(model, input, time, 33);
        data = iddata(output, input, 0.01);
        result = testCase.investigate(model, data);
        zero = result.Records([result.Records.InitialCondition] == "z");
        estimated = result.Records([result.Records.InitialCondition] == "e");
        testCase.verifyEqual(zero.Error(1), 33, 'AbsTol', 1e-10);
        testCase.verifyLessThan(max(abs(estimated.Error)), 1e-8);
        later = result.Summary(result.Summary.InitialCondition == "z" & ...
            result.Summary.Window == "Later", :);
        testCase.verifyEqual(later.Rmse, sqrt(mean(zero.Error(31:end).^2)), 'AbsTol', 1e-12);
        testCase.verifyEqual(later.StartSeconds, 0.3, 'AbsTol', 1e-12);
        full = result.Summary(result.Summary.InitialCondition == "z" & ...
            result.Summary.Window == "Full", :);
        testCase.verifyEqual(full.NormalizedRmse, 1 - zero.FitPercent / 100, 'AbsTol', 1e-10);
        testCase.verifyFalse(result.Repeatability.Available);
        end

        function noiseModelCannotImproveFreeSimulationErrors(testCase)
        rng(12);
        plant = ss(0.8, 0.2, 1, 0, 0.01);
        first = idss(plant);
        second = idss(plant);
        second.K = 0.6;
        input = randn(1000, 1);
        output = filter([0 0.2], [1 -0.8], input) + 0.1 * randn(1000, 1);
        candidates = repmat(testCase.candidate(first), 2, 1);
        candidates(2).name = "different noise model";
        candidates(2).model = second;
        analyzer = model_fitting.linear.SimulationErrorDiagnostics();
        result = analyzer.run(candidates, iddata(output, input, 0.01), testCase.settings());
        records = result.Records([result.Records.InitialCondition] == "z");
        testCase.verifyEqual(numel(records), 2);
        testCase.verifyEqual(records(1).Error, records(2).Error, 'AbsTol', 1e-12);
        testCase.verifyEqual(records(1).FitPercent, records(2).FitPercent, 'AbsTol', 1e-12);
        end

        function persistentInputDrivenErrorSurvivesStartupWindow(testCase)
        rng(21);
        input = randn(2000, 1);
        output = 1.4 * filter([0 0.2], [1 -0.8], input);
        model = tf(0.2, [1 -0.8], 0.01);
        result = testCase.investigate(model, iddata(output, input, 0.01));
        row = result.Summary(result.Summary.InitialCondition == "z" & ...
            result.Summary.Window == "Later", :);
        testCase.verifyTrue(row.CorrelationAvailable);
        testCase.verifyGreaterThan(row.MaximumInputCorrelation, 0.5);
        testCase.verifyEqual(row.InputCorrelationLagSamples, -1);
        testCase.verifyGreaterThan(row.MaximumAutocorrelation, 0.7);
        end

        function repeatableFrequencyContentAndMisalignment(testCase)
        time = (0:999).' * 0.01;
        input = sin(2*pi*6*time);
        run = iddata(input, input, 0.01);
        result = testCase.investigate(tf(0, 1, 0.01), merge(run, run));
        testCase.verifyEqual(numel(result.Records), 4);
        rows = result.Summary(result.Summary.Window == "Full", :);
        testCase.verifyEqual(rows.DominantErrorFrequencyHz, 6 * ones(4, 1), 'AbsTol', 1e-10);
        testCase.verifyEqual(rows.InBandAcPowerFraction, ones(4, 1), 'AbsTol', 1e-10);
        testCase.verifyEqual(sum(rows.SpectrumPower{1}), mean(input.^2), 'AbsTol', 1e-12);
        testCase.verifyTrue(result.Repeatability.Available);
        testCase.verifyEqual(result.Repeatability.RawMeanErrorEnergyFraction, 1, 'AbsTol', 1e-12);
        testCase.verifyEqual(result.Repeatability.BetweenRunStdRms, 0);
        misaligned = iddata(input, circshift(input, 1), 0.01);
        result = testCase.investigate(tf(0, 1, 0.01), merge(run, misaligned));
        testCase.verifyFalse(result.Repeatability.Available);
        testCase.verifySubstring(result.Repeatability.FailureReason, "not aligned");
        end

        function diagnosticScriptReusesExistingFitAndProducesFigures(testCase)
        rng(7);
        model = tf(0.2, [1 -0.8], 0.01);
        input = randn(300, 1);
        output = filter([0 0.2], [1 -0.8], input) + 0.01 * randn(300, 1);
        candidate = testCase.candidate(model);
        modelFit = struct('Candidates', candidate, 'BestCandidate', candidate, ...
            'SelectionSettings', struct('ResidualMaximumLagSamples', 12));
        identification = struct('Validation', iddata(output, input, 0.01), ...
            'Profile', struct('MaximumExcitationHz', 10)); %#ok<NASGU>
        previousVisibility = get(groot, 'DefaultFigureVisible');
        restoreVisibility = onCleanup(@() set(groot, 'DefaultFigureVisible', previousVisibility));
        existingFigures = findall(groot, 'Type', 'figure');
        cleanupFigures = onCleanup(@() close(setdiff(findall(groot, 'Type', 'figure'), existingFigures)));
        set(groot, 'DefaultFigureVisible', 'off');
        captured = evalc("run(which('diagnose_dc_motor_model_errors'));");
        testCase.verifySubstring(captured, 'Simulation-error investigation');
        testCase.verifyEqual(modelFit.BestCandidate, candidate);
        testCase.verifyEqual(height(modelFit.SimulationErrorInvestigation.Summary), 6);
        testCase.verifyEqual(numel(setdiff(findall(groot, 'Type', 'figure'), existingFigures)), 2);
        end

        function unavailableDiagnosticsAreExplicit(testCase)
        input = ones(100, 1);
        result = testCase.investigate(tf(0, 1, 0.01), iddata(input, input, 0.01));
        testCase.verifyFalse(any(result.Summary.CorrelationAvailable));
        testCase.verifyFalse(any(result.Summary.SpectrumAvailable));
        testCase.verifyTrue(all(strlength(result.Summary.CorrelationFailure) > 0));
        candidate = testCase.candidate(nan);
        analyzer = model_fitting.linear.SimulationErrorDiagnostics();
        result = analyzer.run(candidate, iddata(input, input, 0.01), testCase.settings());
        testCase.verifyEmpty(result.Records);
        testCase.verifyEqual(height(result.Failures), 2);
        end
    end

    methods (Access = private)
        function result = investigate(testCase, model, data)
        analyzer = model_fitting.linear.SimulationErrorDiagnostics();
        result = analyzer.run(testCase.candidate(model), data, testCase.settings());
        end

        function candidate = candidate(~, model)
        candidate = struct('name', "nominal", 'model', model, ...
            'familyFinalist', true, 'screenStatus', "PASS", ...
            'StateOrder', 1, 'ValidationMeanNrmse', 0.1);
        end

        function settings = settings(~)
        settings = struct('MaximumLagSamples', 12, ...
            'MaximumExcitationHz', 10, 'StartupFraction', 0.05);
        end
    end
end
