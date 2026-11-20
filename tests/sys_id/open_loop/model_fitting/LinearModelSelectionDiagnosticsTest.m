classdef LinearModelSelectionDiagnosticsTest < matlab.unittest.TestCase
    methods (Test)
        function residualCorrelationsAreNormalized(testCase)
        rng(42);
        sampleCount = 3000;
        sampleTimeSeconds = 0.01;
        maximumLag = 12;
        input = randn(sampleCount, 1);
        whiteResidual = randn(sampleCount, 1);
        zeroModel = tf(0, 1, sampleTimeSeconds);
        whiteData = iddata(whiteResidual, input, sampleTimeSeconds);

        whiteDiagnostics = model_fitting.ModelFitMetrics.residual_diagnostics( ...
            whiteData, zeroModel, maximumLag);
        testCase.verifyTrue(whiteDiagnostics.Available);
        testCase.verifyEqual( ...
            numel(whiteDiagnostics.AutocorrelationValues), maximumLag);
        testCase.verifyGreaterThanOrEqual( ...
            min(whiteDiagnostics.AutocorrelationValues), -1 - 1e-12);
        testCase.verifyLessThanOrEqual( ...
            max(whiteDiagnostics.AutocorrelationValues), 1 + 1e-12);
        testCase.verifyGreaterThanOrEqual( ...
            min(whiteDiagnostics.InputResidualCrossCorrelationValues), -1 - 1e-12);
        testCase.verifyLessThanOrEqual( ...
            max(whiteDiagnostics.InputResidualCrossCorrelationValues), 1 + 1e-12);
        testCase.verifyEqual( ...
            whiteDiagnostics.AutocorrelationSampleCounts, ...
            (sampleCount - (1:maximumLag)).');

        scaled = model_fitting.ModelFitMetrics.residual_diagnostics( ...
            iddata(1000 * whiteResidual, 100 * input, sampleTimeSeconds), ...
            zeroModel, maximumLag);
        testCase.verifyEqual(scaled.AutocorrelationValues, ...
            whiteDiagnostics.AutocorrelationValues, "AbsTol", 1e-12);
        testCase.verifyEqual(scaled.InputResidualCrossCorrelationValues, ...
            whiteDiagnostics.InputResidualCrossCorrelationValues, "AbsTol", 1e-12);

        coloredResidual = filter(1, [1 -0.8], randn(sampleCount, 1));
        coloredData = iddata(coloredResidual, input, sampleTimeSeconds);
        coloredDiagnostics = model_fitting.ModelFitMetrics.residual_diagnostics( ...
            coloredData, zeroModel, maximumLag);
        testCase.verifyGreaterThan( ...
            coloredDiagnostics.AutocorrelationValues(1), 0.65);

        inputCorrelatedOutput = input + 0.05 * randn(sampleCount, 1);
        correlatedData = iddata( ...
            inputCorrelatedOutput, input, sampleTimeSeconds);
        correlatedDiagnostics = model_fitting.ModelFitMetrics.residual_diagnostics( ...
            correlatedData, zeroModel, maximumLag);
        zeroLagIndex = maximumLag + 1;
        testCase.verifyGreaterThan( ...
            correlatedDiagnostics.InputResidualCrossCorrelationValues(zeroLagIndex), ...
            0.95);
        end

        function explicitInputDelayIsNotSameSampleFeedthrough(testCase)
        sampleTimeSeconds = 0.01;
        immediateModel = tf(1, 1, sampleTimeSeconds);
        delayedModel = tf(1, 1, sampleTimeSeconds, "InputDelay", 1);
        strictlyProperModel = ss(0.5, 1, 1, 0, sampleTimeSeconds);

        immediate = model_fitting.ModelFitMetrics.direct_feedthrough_diagnostics( ...
            immediateModel, 1e-9);
        delayed = model_fitting.ModelFitMetrics.direct_feedthrough_diagnostics( ...
            delayedModel, 1e-9);
        strictlyProper = ...
            model_fitting.ModelFitMetrics.direct_feedthrough_diagnostics( ...
                strictlyProperModel, 1e-9);

        testCase.verifyTrue(immediate.HasSameSampleFeedthrough);
        testCase.verifyEqual(immediate.EffectiveInputDelaySamples, 0);
        testCase.verifyFalse(delayed.HasSameSampleFeedthrough);
        testCase.verifyEqual(delayed.MaximumDirectFeedthroughMagnitude, 1, ...
            "AbsTol", 1e-12);
        testCase.verifyEqual(delayed.EffectiveInputDelaySamples, 1);
        testCase.verifyFalse(strictlyProper.HasSameSampleFeedthrough);
        testCase.verifyEqual(strictlyProper.EffectiveInputDelaySamples, 1);
        end

        function repeatabilityRequiresAlignedInputRuns(testCase)
        rng(8);
        sampleCount = 500;
        input = randn(sampleCount, 1);
        output = filter(1, [1 -0.6], input);
        validation = struct( ...
            "InputData", {{input, input}}, ...
            "OutputData", {{output, output + 0.03 * randn(sampleCount, 1)}});

        repeatability = model_fitting.ModelFitMetrics.validation_repeatability( ...
            validation);
        testCase.verifyTrue(repeatability.Available);
        testCase.verifyEqual(repeatability.RunCount, 2);
        testCase.verifyGreaterThan(repeatability.NormalizedOutputSpread, 0);

        misalignedValidation = validation;
        misalignedInput = input;
        misalignedInput(1) = misalignedInput(1) + 1;
        misalignedValidation.InputData{2} = misalignedInput;
        misalignedRepeatability = ...
            model_fitting.ModelFitMetrics.validation_repeatability( ...
                misalignedValidation);
        testCase.verifyFalse(misalignedRepeatability.Available);
        end

        function validationEquivalencePrefersSimplerCandidate(testCase)
        candidateRows = testCase.candidate_rows();
        settings = struct( ...
            "MinimumValidationFitPercent", 70, ...
            "ValidationPracticalEquivalenceNrmse", 0.01, ...
            "ValidationRepeatabilityAvailable", true, ...
            "ValidationRepeatabilityRunCount", 3, ...
            "ResidualSignificanceLevel", 0.01, ...
            "ResidualMaximumLagSamples", 2);
        selector = model_fitting.linear.LinearModelSelector();

        selection = selector.select(candidateRows, settings, 1e-9);

        testCase.verifyEqual(selection.BestCandidate.name, "simpler");
        testCase.verifyTrue(selection.Candidates(1).WithinFamilyValidationPracticalEquivalent);
        testCase.verifyTrue(selection.Candidates(2).WithinFamilyValidationPracticalEquivalent);
        testCase.verifyFalse(selection.Candidates(3).WithinFamilyValidationPracticalEquivalent);
        testCase.verifyEqual(selection.Candidates(2).familyRank, 1);
        testCase.verifyEqual(selection.Candidates(3).familyRank, 3);
        testCase.verifyEqual(selection.BestCandidate.BIC, 50);
        testCase.verifyEqual(selection.SelectedValidationPracticalEquivalenceMargin, 0.01);
        end
        function lagConventionAndDegenerateSignals(testCase)
        rng(23);
        input = randn(1000, 1);
        residual = [0; input(1:end-1)];
        [values, counts] = model_fitting.ModelFitMetrics.normalized_cross_correlation( ...
            residual, input, 3);
        % Positive lag is corr(e(t),u(t+lag)); causal one-sample response is -1.
        testCase.verifyEqual(values(3), 1, "AbsTol", 1e-12);
        testCase.verifyEqual(counts(3), 999);
        testCase.verifyError(@() model_fitting.ModelFitMetrics.normalized_autocorrelation( ...
            ones(100, 1), 3), "SYSID:UndefinedResidualCorrelation");
        testCase.verifyError(@() model_fitting.ModelFitMetrics.normalized_autocorrelation( ...
            [1; 2], 3), "SYSID:InvalidResidualCorrelationSignal");
        end

        function tfestDelayConventionPreservesOneSampleResponse(testCase)
        rng(31);
        input = randn(600, 1);
        output = filter([0 0.2], [1 -0.7], input);
        data = iddata(output, input, 0.01);
        for poleCount = 1:3
            model = tfest(data, poleCount, 0, 1, "Ts", 0.01, "Feedthrough", true);
            diagnostics = model_fitting.ModelFitMetrics.direct_feedthrough_diagnostics( ...
                model, 1e-9);
            testCase.verifyFalse(diagnostics.HasSameSampleFeedthrough);
            testCase.verifyEqual(diagnostics.EffectiveInputDelaySamples, 1);
        end
        outputDelayed = ss(0.5, 1, 1, 1, 0.01, "OutputDelay", 2);
        diagnostics = model_fitting.ModelFitMetrics.direct_feedthrough_diagnostics( ...
            outputDelayed, 1e-9);
        testCase.verifyFalse(diagnostics.HasSameSampleFeedthrough);
        testCase.verifyEqual(diagnostics.EffectiveInputDelaySamples, 2);
        end

        function tinyResidualDifferencesDoNotOverrideComplexity(testCase)
        candidates = testCase.candidate_rows();
        candidates(2).ResidualDiagnostics.MaximumNormalizedResidualBias = 1e-5;
        candidates(2).ResidualDiagnostics.AutocorrelationValues = [0.02; 0.03];
        selection = testCase.select_candidates(candidates);
        testCase.verifyEqual(selection.BestCandidate.name, "simpler");
        testCase.verifyFalse(selection.BestCandidate.ResidualDiagnostics.SignificanceAvailable);
        testCase.verifyTrue(isnan(selection.BestCandidate.ResidualDiagnostics.AutocorrelationSignificantCount));
        end

        function practicalEquivalenceProtectsEveryRun(testCase)
        candidates = testCase.candidate_rows();
        candidates(2).ValidationNrmseByExperiment = [0.09; 0.12];
        selection = testCase.select_candidates(candidates);
        testCase.verifyEqual(selection.BestCandidate.name, "complex-best-fit");
        testCase.verifyFalse(selection.Candidates(2).WithinFamilyValidationPracticalEquivalent);
        end

        function globalEquivalenceDoesNotAccumulateFamilyMargins(testCase)
        candidates = testCase.candidate_rows();
        candidates(3).family = "ssest";
        candidates(3).ValidationMeanNrmse = 0.114;
        candidates(3).ValidationNrmseByExperiment = [0.114; 0.114];
        selection = testCase.select_candidates(candidates);
        testCase.verifyEqual(selection.BestCandidate.name, "simpler");
        testCase.verifyFalse(selection.Candidates(3).GlobalValidationPracticalEquivalent);
        end

        function essentialScreensAndUnavailableDiagnostics(testCase)
        candidates = testCase.candidate_rows();
        candidates(1).model = ss(1.1, 1, 1, 0, 0.01);
        candidates(3).model = ss(0.5, 1, 1, 1, 0.01);
        candidates(2).ResidualDiagnostics = ...
            model_fitting.ModelFitMetrics.unavailable_residual_diagnostics("synthetic failure");
        selection = testCase.select_candidates(candidates);
        testCase.verifyEqual(selection.BestCandidate.name, "simpler");
        testCase.verifySubstring(selection.Candidates(1).rejectionReasons, "unstable");
        testCase.verifySubstring(selection.Candidates(3).rejectionReasons, "same-sample D");
        testCase.verifyFalse(selection.BestCandidate.ResidualDiagnostics.Available);
        testCase.verifyEqual(selection.ResidualAdequacy.Status, "Unavailable");
        end

        function selectedResidualAdequacyDistinguishesMissingInferenceAndStructure(testCase)
        candidates = testCase.candidate_rows();
        selector = model_fitting.linear.LinearModelSelector();
        settings = testCase.settings();
        selection = selector.select(candidates(2), settings, 1e-9);
        testCase.verifyEqual(selection.ResidualAdequacy.Status, "NotAssessed");
        settings.ResidualWhiteNoiseInferenceEnabled = true;
        candidates(2).ResidualDiagnostics.AutocorrelationValues(:) = 0.9;
        selection = selector.select(candidates(2), settings, 1e-9);
        testCase.verifyEqual(selection.ResidualAdequacy.Status, "StructuredResiduals");
        candidates(2).ResidualDiagnostics.AutocorrelationValues(:) = 0;
        candidates(2).ResidualDiagnostics.InputResidualCrossCorrelationValues(:) = 0;
        selection = selector.select(candidates(2), settings, 1e-9);
        testCase.verifyEqual(selection.ResidualAdequacy.Status, "NoSignificantStructureDetected");
        end

        function assertedWhiteNullDetectsSyntheticStructure(testCase)
        rng(42);
        input = randn(3000, 1);
        candidates = testCase.candidate_rows();
        signals = {randn(3000, 1), filter(1, [1 -0.8], randn(3000, 1)), input};
        for index = 1:3
            data = iddata(signals{index}, input, 0.01);
            candidates(index).ResidualDiagnostics = ...
                model_fitting.ModelFitMetrics.residual_diagnostics(data, tf(0, 1, 0.01), 12);
        end
        settings = testCase.settings();
        settings.ResidualWhiteNoiseInferenceEnabled = true;
        selector = model_fitting.linear.LinearModelSelector();
        selection = selector.select(candidates, settings, 1e-9);
        diagnostics = [selection.Candidates.ResidualDiagnostics];
        testCase.verifyEqual(diagnostics(1).AutocorrelationSignificantCount, 0);
        testCase.verifyGreaterThan(diagnostics(2).AutocorrelationSignificantCount, 0);
        testCase.verifyGreaterThan(diagnostics(3).InputResidualSignificantCount, 0);
        testCase.verifyTrue(diagnostics(1).SignificanceAvailable);
        end

        function acquiredRunsAndExtrapolationStaySeparate(testCase)
        rng(19);
        input = randn(600, 1);
        model = idtf([0 0.2], [1 -0.7], 0.01);
        output = filter([0 0.2], [1 -0.7], input);
        firstRun = iddata(output, input, 0.01);
        secondRun = iddata(output + 0.001 * randn(600, 1), input, 0.01);
        data = merge(firstRun, secondRun);
        metrics = model_fitting.ModelFitMetrics.evaluate_dataset( ...
            data, model, compareOptions("InitialCondition", "z"));
        testCase.verifyEqual(numel(metrics.FitPercentByExperiment), 2);
        testCase.verifyGreaterThan(metrics.MinimumFitPercent, 99);
        candidates = testCase.candidate_rows();
        for index = 1:numel(candidates)
            candidates(index).ExtrapolationMeanFitPercent = -1000 * index;
        end
        selection = testCase.select_candidates(candidates);
        testCase.verifyEqual(selection.BestCandidate.name, "simpler");
        end

        function complexityAndFrequencyDiagnostics(testCase)
        model = idtf([0 0.2], [1 -0.7], 0.01);
        complexity = model_fitting.ModelFitMetrics.model_complexity(model);
        testCase.verifyEqual(complexity.StateOrder, 1);
        testCase.verifyTrue(isfinite(complexity.FreeParameterCount));
        cancelled = tf([1 -0.5], conv([1 -0.5], [1 -0.7]), 0.01);
        cancellation = model_fitting.ModelFitMetrics.model_complexity(cancelled);
        testCase.verifyEqual(cancellation.MinrealRemovedStateCount, 1);
        testCase.verifyLessThan(cancellation.MinimumPoleZeroRelativeDistance, 1e-12);
        testCase.verifyEqual(complexity.StabilityMargin, 0.3, "AbsTol", 1e-12);
        diagnostics = model_fitting.ModelFitMetrics.frequency_support_diagnostics(model, 5);
        testCase.verifyEqual(diagnostics.SupportedBandMaximumHz, 5);
        testCase.verifyEqual(diagnostics.NyquistFrequencyHz, 50);
        testCase.verifyTrue(isfinite(diagnostics.OutOfBandPeakGain));
        end
        function outOfBandPeakPreservesMaximumEntryForMimo(testCase)
        resonanceHz = 17.3;
        plant = c2d(tf((2*pi*resonanceHz)^2, ...
            [1 0.002*(2*pi*resonanceHz) (2*pi*resonanceHz)^2]), 0.001, 'tustin');
        siso = model_fitting.ModelFitMetrics.frequency_support_diagnostics(plant, 5);
        mimo = model_fitting.ModelFitMetrics.frequency_support_diagnostics([plant plant], 5);
        testCase.verifyGreaterThan(siso.OutOfBandPeakGain, 400);
        testCase.verifyEqual(mimo.OutOfBandPeakGain, siso.OutOfBandPeakGain, 'RelTol', 1e-6);
        expectedHz = atan(pi*resonanceHz*0.001)/(pi*0.001);
        testCase.verifyEqual(siso.OutOfBandPeakFrequencyHz, expectedHz, 'AbsTol', 0.01);
        end

        function equalComplexityPreservesValidationAdvantage(testCase)
        % Exercise both within-family selection and cross-family ranking with
        % the reported fits, even when a broad band admits all three models.
        for sameFamily = [true false]
            candidates = testCase.candidate_rows();
            fits = [80.67 85.76 87.03];
            names = ["ARX na=1 nb=1 nk=3", "TF np=1 nz=0 nk=1", "TF np=1 nz=0 nk=2"];
            for index = 1:3
                candidates(index).name = names(index);
                candidates(index).StateOrder = 1;
                candidates(index).FreeParameterCount = 2;
                candidates(index).ValidationMeanNrmse = 1 - fits(index) / 100;
                candidates(index).ValidationNrmseByExperiment = ...
                    repmat(candidates(index).ValidationMeanNrmse, 2, 1);
                candidates(index).ValidationFitPercentByExperiment = repmat(fits(index), 2, 1);
                candidates(index).ValidationMinimumFitPercent = fits(index);
                % Favor the worse fits on every secondary diagnostic.
                candidates(index).ResidualDiagnostics.MaximumAutocorrelation = 0.01 * index;
                candidates(index).ResidualDiagnostics.MaximumInputResidualCrossCorrelation = 0.01 * index;
                candidates(index).ResidualDiagnostics.MaximumNormalizedResidualBias = 0.001 * index;
                candidates(index).MinimumPoleZeroRelativeDistance = 1 / index;
                candidates(index).MinrealRemovedStateCount = index - 1;
                candidates(index).BIC = index;
            end
            if ~sameFamily
                candidates(1).family = "arx";
            end
            settings = testCase.settings();
            settings.ValidationPracticalEquivalenceNrmse = 0.1;
            selector = model_fitting.linear.LinearModelSelector();
            selection = selector.select(candidates, settings, 1e-9);
            testCase.verifyEqual(selection.BestCandidate.name, names(3));
            testCase.verifyTrue(all([selection.Candidates.GlobalValidationPracticalEquivalent]));
            testCase.verifyTrue(selection.Candidates(3).familyFinalist);
        end
        end
    end

    methods (Access = private)
        function settings = settings(~)
        settings = struct("MinimumValidationFitPercent", 70, ...
            "ValidationPracticalEquivalenceNrmse", 0.01, ...
            "ValidationRepeatabilityAvailable", true, ...
            "ValidationRepeatabilityRunCount", 3, ...
            "ResidualSignificanceLevel", 0.01, "ResidualMaximumLagSamples", 12);
        end

        function selection = select_candidates(testCase, candidates)
        selector = model_fitting.linear.LinearModelSelector();
        selection = selector.select(candidates, testCase.settings(), 1e-9);
        end

        function candidateRows = candidate_rows(~)
        sampleTimeSeconds = 0.01;
        stableModel = ss(0.5, 1, 0.1, 0, sampleTimeSeconds);
        residualDiagnostics = struct( ...
            "Available", true, ...
            "FailureReason", "", ...
            "AutocorrelationValues", [0.01; 0.02], ...
            "AutocorrelationSampleCounts", [500; 499], ...
            "InputResidualCrossCorrelationValues", [0.01; -0.01], ...
            "InputResidualSampleCounts", [500; 500], ...
            "MaximumNormalizedResidualBias", 0, ...
            "MaximumAutocorrelation", 0.02, ...
            "MaximumInputResidualCrossCorrelation", 0.01, ...
            "AutocorrelationSignificantCount", 0, ...
            "InputResidualSignificantCount", 0, ...
            "FamilywiseCriticalLimit", nan, ...
            "AutocorrelationCriticalLimits", zeros(0, 1), ...
            "InputResidualCriticalLimits", zeros(0, 1), ...
            "ResidualStructureEnergy", 0, ...
            "MaximumSignificantResidualCorrelation", 0, ...
            "FamilywiseTestCount", 0, ...
            "SignificanceLevel", nan);
        template = struct( ...
            "name", "", ...
            "family", "tfest", ...
            "model", stableModel, ...
            "ValidationEvaluationAvailable", true, ...
            "ValidationEvaluationFailure", "", ...
            "ValidationFitPercentByExperiment", [90; 90], ...
            "ValidationMinimumFitPercent", 90, ...
            "ValidationMeanNrmse", 0.1, ...
            "ValidationNrmseByExperiment", [0.1; 0.1], ...
            "ResidualDiagnostics", residualDiagnostics, ...
            "StateOrder", 1, ...
            "FreeParameterCount", 5, ...
            "MinrealRemovedStateCount", 0, ...
            "MinimumPoleZeroRelativeDistance", 0.5, ...
            "BIC", nan, ...
            "stabilityCheckAvailable", false, ...
            "stabilityCheckPassed", false, ...
            "stabilityCheckFailure", "", ...
            "feedthroughCheckAvailable", false, ...
            "hasDirectFeedthrough", false, ...
            "maximumDirectFeedthroughMagnitude", nan, ...
            "effectiveInputDelaySamples", nan, ...
            "feedthroughDescription", "not checked", ...
            "feedthroughCheckFailure", "", ...
            "screenStatus", "", ...
            "rejectionReasons", "", ...
            "selectionNote", "", ...
            "familyFinalist", false, ...
            "WithinFamilyValidationPracticalEquivalent", false, ...
            "FamilyValidationPracticalEquivalenceMargin", nan, ...
            "GlobalValidationPracticalEquivalent", false, ...
            "GlobalValidationPracticalEquivalenceMargin", nan, ...
            "FamilyValidationPairedNrmseDelta", nan, ...
            "FamilyValidationPairedNrmseDeltaStandardError", nan, ...
            "GlobalValidationPairedNrmseDelta", nan, ...
            "GlobalValidationPairedNrmseDeltaStandardError", nan, ...
            "familyRank", nan, ...
            "selectionRank", nan);
        candidateRows = repmat(template, 3, 1);
        candidateRows(1).name = "complex-best-fit";
        candidateRows(1).ValidationMeanNrmse = 0.1;
        candidateRows(1).ValidationNrmseByExperiment = [0.1; 0.1];
        candidateRows(1).ValidationFitPercentByExperiment = [90; 90];
        candidateRows(1).ValidationMinimumFitPercent = 90;
        candidateRows(1).StateOrder = 2;
        candidateRows(1).FreeParameterCount = 12;
        candidateRows(1).BIC = 1;

        candidateRows(2).name = "simpler";
        candidateRows(2).ValidationMeanNrmse = 0.105;
        candidateRows(2).ValidationNrmseByExperiment = [0.105; 0.105];
        candidateRows(2).ValidationFitPercentByExperiment = [89.5; 89.5];
        candidateRows(2).ValidationMinimumFitPercent = 89.5;
        candidateRows(2).StateOrder = 1;
        candidateRows(2).FreeParameterCount = 5;
        candidateRows(2).BIC = 50;

        candidateRows(3).name = "outside-equivalence";
        candidateRows(3).ValidationMeanNrmse = 0.2;
        candidateRows(3).ValidationNrmseByExperiment = [0.2; 0.2];
        candidateRows(3).ValidationFitPercentByExperiment = [80; 80];
        candidateRows(3).ValidationMinimumFitPercent = 80;
        candidateRows(3).StateOrder = 1;
        candidateRows(3).FreeParameterCount = 2;
        candidateRows(3).BIC = -100;
        end
    end
end
