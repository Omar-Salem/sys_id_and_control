classdef LinearModelWorkflowTest < matlab.unittest.TestCase
    methods (Test)
        function fittingRetainsResultsWithoutAutomaticInvestigation(testCase)
        rng(62);
        input = randn(200, 1);
        output = filter([zeros(1, 4) 0.2], [1 -0.7], input);
        first = iddata(output + 0.005 * randn(200, 1), input, 0.01);
        second = iddata(output + 0.005 * randn(200, 1), input, 0.01);
        data = merge(first, second);
        identification = struct('Training', data, 'Validation', data, ...
            'Extrapolation', data, 'Profile', struct( ...
                'MaximumExcitationHz', 10, 'SampleTimeSeconds', 0.01)); %#ok<NASGU>
        settings = struct('MinimumValidationFitPercent', 70, ...
            'ValidationPracticalEquivalenceNrmse', 0.001, ...
            'ResidualSignificanceLevel', 0.01, 'ResidualMaximumLagSamples', 12); %#ok<NASGU>
        previousVisibility = get(groot, 'DefaultFigureVisible');
        restoreVisibility = onCleanup(@() set(groot, 'DefaultFigureVisible', previousVisibility));
        existingFigures = findall(groot, 'Type', 'figure');
        cleanupFigures = onCleanup(@() close(setdiff(findall(groot, 'Type', 'figure'), existingFigures)));
        set(groot, 'DefaultFigureVisible', 'off');
        fitter = model_fitting.linear.LinearModelFitter(); %#ok<NASGU>
        dynamics = struct('InputDelay', 0.01, 'InputDelayLowerConfidence', 0, ...
            'InputDelayUpperConfidence', 0.08, 'SettlingTime', 0.2); %#ok<NASGU> Used by evalc.
        captured = evalc("result = fitter.run(identification, struct('CandidateOrders', 1), dynamics, settings, 1e-9);");
        testCase.verifyTrue(all(ismember([0 1 2 4 8], result.InputDelayCandidates)));
        testCase.verifyEqual(result.DelaySearchBoundsSamples, [0 20]);
        testCase.verifyEqual(result.SelectedDelayAtSearchBoundary, ...
            ismember(result.BestCandidate.InputDelaySamples, [0 20]));
        for family = ["tfest", "arx", "ssest"]
            candidates = result.Candidates(string({result.Candidates.family}) == family);
            testCase.verifyEqual(unique([candidates.InputDelaySamples]), result.InputDelayCandidates);
        end
        stateCandidates = result.Candidates(string({result.Candidates.family}) == "ssest");
        for candidate = stateCandidates(:).'
            testCase.verifyEqual(candidate.model.InputDelay, candidate.InputDelaySamples);
        end
        testCase.verifyEqual(result.PolynomialOrders, 1);
        testCase.verifyEqual(result.MaximumSearchOrder, 1);
        testCase.verifySubstring(captured, 'Linear model screening');
        testCase.verifyFalse(ismember('SimulationErrorInvestigation', fieldnames(result)));
        testCase.verifyEqual(result.SelectionSettings.ValidationPracticalEquivalenceNrmse, 0.001);
        testCase.verifyGreaterThan(result.BestCandidate.ValidationMeanFitPercent, 95);
        testCase.verifyEqual(numel(result.FamilyFinalists), 3);
        testCase.verifyEqual(height(result.CandidateReport), numel(result.Candidates));
        testCase.verifyEqual(numel(result.BestCandidate.ValidationFitPercentByExperiment), 2);
        testCase.verifyEqual(numel(result.BestCandidate.ExtrapolationFitPercentByExperiment), 2);
        testCase.verifyFalse(result.BestCandidate.hasDirectFeedthrough);
        testCase.verifyEqual(numel(setdiff(findall(groot, 'Type', 'figure'), existingFigures)), 5);
        end

        function zeroTransportDelayFitsStrictlyCausalDynamics(testCase)
        rng(91);
        input = randn(200, 1);
        output = filter([0 0.2], [1 -0.7], input) + 0.001 * randn(200, 1);
        data = iddata(output, input, 0.01);
        data = merge(data, data);
        identification = struct('Training', data, 'Validation', data, 'Extrapolation', data, ...
            'Profile', struct('MaximumExcitationHz', 10, 'SampleTimeSeconds', 0.01));
        dynamics = struct('InputDelay', 0, 'InputDelayLowerConfidence', 0, 'InputDelayUpperConfidence', 0, 'SettlingTime', 0.2);
        settings = struct('MinimumValidationFitPercent', 70, 'ResidualSignificanceLevel', 0.01, ...
            'ResidualMaximumLagSamples', 12);
        previousVisibility = get(groot, 'DefaultFigureVisible');
        restoreVisibility = onCleanup(@() set(groot, 'DefaultFigureVisible', previousVisibility));
        existingFigures = findall(groot, 'Type', 'figure');
        cleanupFigures = onCleanup(@() close(setdiff(findall(groot, 'Type', 'figure'), existingFigures)));
        set(groot, 'DefaultFigureVisible', 'off');
        fitter = model_fitting.linear.LinearModelFitter();
        captured = evalc("result = fitter.run(identification, struct('CandidateOrders', 1), dynamics, settings, 1e-9);");
        testCase.verifySubstring(captured, 'Selected model');
        testCase.verifyEqual(result.DelaySearch.Evidence.ProbeSamples, 0);
        testCase.verifyTrue(ismember(0, result.InputDelayCandidates));
        testCase.verifyFalse(result.BestCandidate.hasDirectFeedthrough);
        testCase.verifyGreaterThan(result.BestCandidate.ValidationMeanFitPercent, 95);
        for family = ["tfest", "ssest"]
            rows = result.Candidates(string({result.Candidates.family}) == family & ...
                [result.Candidates.InputDelaySamples] == 0);
            testCase.verifyTrue(any([rows.screenStatus] == "PASS"));
            testCase.verifyTrue(all([rows.maximumDirectFeedthroughMagnitude] <= 1e-9));
        end
        end

        function failedEstimationsRemainInTheSavedCandidateReport(testCase)
        rng(86);
        input = randn(200, 1);
        output = filter([0 0.2], [1 -0.7], input);
        data = iddata(output, input, 0.01);
        data = merge(data, data);
        identification = struct('Training', data, 'Validation', data, 'Extrapolation', data, ...
            'Profile', struct('MaximumExcitationHz', 10, 'SampleTimeSeconds', 0.01));
        dynamics = struct('InputDelay', 0.01, 'InputDelayLowerConfidence', 0.01, 'InputDelayUpperConfidence', 0.01, 'SettlingTime', 0.2);
        settings = struct('MinimumValidationFitPercent', 70, 'ResidualSignificanceLevel', 0.01, ...
            'ResidualMaximumLagSamples', 12);
        previousVisibility = get(groot, 'DefaultFigureVisible');
        restoreVisibility = onCleanup(@() set(groot, 'DefaultFigureVisible', previousVisibility));
        existingFigures = findall(groot, 'Type', 'figure');
        cleanupFigures = onCleanup(@() close(setdiff(findall(groot, 'Type', 'figure'), existingFigures)));
        set(groot, 'DefaultFigureVisible', 'off');
        fitter = model_fitting.linear.LinearModelFitter();
        % Deliberately invalid structures exercise estimator failure recording.
        captured = evalc("result = fitter.run(identification, struct('CandidateOrders', [1 -1]), dynamics, settings, 1e-9);");
        testCase.verifySubstring(captured, 'Failed');
        testCase.assertNotEmpty(result.Failures);
        testCase.verifyTrue(all(strlength([result.Failures.FitFailure]) > 0));
        testCase.verifyTrue(all([result.Failures.screenStatus] == "REJECT"));
        testCase.verifyTrue(all(ismember(string({result.Failures.name}), result.CandidateReport.Candidate)));
        testCase.verifyEqual(height(result.CandidateReport), numel(result.Candidates));
        testCase.verifyGreaterThan(result.BestCandidate.ValidationMeanFitPercent, 95);
        testCase.verifyEqual(result.ResidualAdequacy.Status, "NotAssessed");
        end

        function familySpreadPreservesFrequencyGridAndEnvelope(testCase)
        [fit, identification] = testCase.spread_inputs();
        estimator = model_fitting.linear.LinearModelUncertaintyEstimator();
        result = estimator.run(fit, identification, 2);
        testCase.verifyEqual(result.FrequencyRadPerSecond, 2*pi*(1:10).', 'AbsTol', 1e-12);
        testCase.verifyEqual(result.NyquistRadPerSecond, 100*pi, 'AbsTol', 1e-12);
        testCase.verifyEqual(result.CandidateRelativeErrors(:, 1), zeros(10, 1), 'AbsTol', 1e-12);
        testCase.verifyGreaterThanOrEqual(result.RelativeErrorEnvelope, ...
            max(result.CandidateRelativeErrors, [], 2) - 1e-6);
        testCase.verifyClass(result.UncertainPlant, 'uss');
        testCase.verifyEqual(result.RelativeErrorEnvelope, ...
            abs(reshape(freqresp(result.UncertaintyWeight, result.FrequencyRadPerSecond), [], 1)));
        testCase.verifyEqual(result.WorstCaseRelativeError, max(result.RelativeErrorEnvelope));
        testCase.verifyEqual(numel(result.FamilyBestCandidates), 2);
        end

        function uncertaintyWeightCoversFrequencyDependentSpread(testCase)
        [fit, identification] = testCase.spread_inputs();
        fit.FamilyFinalists(2).model = tf(0.3, [1 -0.6], 0.01);
        estimator = model_fitting.linear.LinearModelUncertaintyEstimator();
        result = estimator.run(fit, identification, 2);
        spread = max(result.CandidateRelativeErrors, [], 2);
        testCase.verifyGreaterThan(max(spread) - min(spread), 0.1);
        testCase.verifyGreaterThanOrEqual(result.RelativeErrorEnvelope, spread - 1e-6);
        testCase.verifyTrue(isstable(result.UncertaintyWeight));
        testCase.verifyEqual( ...
            freqresp(result.UncertainPlant.NominalValue, result.FrequencyRadPerSecond), ...
            freqresp(fit.BestModel, result.FrequencyRadPerSecond), 'AbsTol', 1e-12);
        end

        function unsupportedSpreadInputsFailExplicitly(testCase)
        [fit, identification] = testCase.spread_inputs();
        estimator = model_fitting.linear.LinearModelUncertaintyEstimator();
        oneFamily = fit;
        oneFamily.FamilyFinalists = fit.FamilyFinalists(1);
        testCase.verifyError(@() estimator.run(oneFamily, identification, 2), ...
            'ModelUncertainty:InsufficientModelFamilies');
        narrow = identification;
        narrow.Profile.MaximumExcitationHz = 0.5;
        testCase.verifyError(@() estimator.run(fit, narrow, 2), ...
            'ModelUncertainty:InsufficientFrequencyRange');
        fit.BestModel = [fit.BestModel; fit.BestModel];
        testCase.verifyError(@() estimator.run(fit, identification, 2), ...
            'ModelUncertainty:MimoPlantUnsupported');
        end
    end

    methods (Access = private)
        function [fit, identification] = spread_inputs(~)
        nominal = tf(0.2, [1 -0.8], 0.01);
        candidates = struct('name', {"nominal", "alternative", "duplicate family"}, ...
            'family', {"tfest", "arx", "arx"}, ...
            'model', {nominal, 1.2*nominal, 2*nominal});
        fit = struct('BestModel', nominal, 'FamilyFinalists', candidates);
        data = merge(iddata(zeros(100, 1), zeros(100, 1), 0.01), ...
            iddata(zeros(200, 1), zeros(200, 1), 0.01));
        identification = struct('Training', data, 'Profile', ...
            struct('MaximumExcitationHz', 10, 'SampleTimeSeconds', 0.01));
        end
    end
end
