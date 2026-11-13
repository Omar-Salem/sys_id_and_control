classdef DataRichnessAnalysis
    methods
        function result = run(obj, identification, systemDynamics)
        training = identification.Training;
        validation = identification.Validation;
        extrapolation = identification.Extrapolation;

        order = obj.discover_order(training);
        hankelRows = 2 * max(order.CandidateOrders);
        [checkTable, diagnosisTable] = obj.check_data_sets( ...
            {training, validation, extrapolation}, ...
            ["Training Data"; "Validation Data"; "Extrapolation Data"], ...
            hankelRows, ...
            systemDynamics.BandwidthHz);

        result = struct( ...
            "OrderDiscoveryModel", order.OrderDiscoveryModel, ...
            "HankelSingularValues", order.HankelSingularValues, ...
            "NormalizedHankelSingularValues", order.NormalizedHankelSingularValues, ...
            "CumulativeHankelSingularValues", order.CumulativeHankelSingularValues, ...
            "EstimatedOrder", order.EstimatedOrder, ...
            "CandidateOrders", order.CandidateOrders, ...
            "DominantGapRatio", order.DominantGapRatio, ...
            "CapturedEnergy", order.CapturedEnergy, ...
            "OrderReductionSupported", order.OrderReductionSupported, ...
            "OrderSelectionReason", order.OrderSelectionReason, ...
            "HankelRows", hankelRows, ...
            "CheckTable", checkTable, ...
            "DiagnosisTable", diagnosisTable);

        obj.print_order_verdict(result);
        obj.plot_order_diagnostic(result);
        obj.print_richness_summary(checkTable, diagnosisTable);
        end
    end

    methods (Static)
        function require_usable(result)
        if any(result.CheckTable.OverallCheck == "FAIL")
            error('SYSID:InsufficientRichness', ...
                'Dataset richness failed. Review richness.CheckTable and richness.DiagnosisTable before fitting.');
        end
        end

        function matrix = input_hankel_matrix(experiments, rowCount)
        blocks = cell(size(experiments));
        for experiment = 1:numel(experiments)
            input = experiments{experiment};
            if isvector(input)
                input = input(:);
            end
            channels = cell(1, size(input, 2));
            for channel = 1:numel(channels)
                values = input(:, channel);
                channels{channel} = hankel(values(1:rowCount), values(rowCount:end));
            end
            blocks{experiment} = vertcat(channels{:});
        end
        matrix = horzcat(blocks{:});
        end
    end

    methods
        function order = discover_order(~, training)
        options = n4sidOptions("EnforceStability", true, "Display", "off");
        orderDiscoveryModel = n4sid(training,"best","Feedthrough",false,options);
        order = DataRichnessAnalysis.select_order(hsvd(orderDiscoveryModel));
        order.OrderDiscoveryModel = orderDiscoveryModel;
        end
    end

    methods (Static)
        function order = select_order(hankelSingularValues)
        % HSV gaps reduce an already-selected N4SID model; absence of a gap
        % does not invalidate that model or the experiment's excitation.
        orderSearchCumulativeLimit = 0.95;
        minimumElbowDropRatio = 2.0;
        orderDiscoveryModel = [];
        hankelSingularValues = hankelSingularValues(:);

        if isempty(hankelSingularValues) || any(~isfinite(hankelSingularValues)) || ...
                any(hankelSingularValues < 0) || sum(hankelSingularValues) <= eps
            error("SYSID:HankelSingularValueFailed", ...
                "HSV order discovery failed because the Hankel singular values are not usable.");
        end

        normalizedHankelSingularValues = hankelSingularValues / sum(hankelSingularValues);
        cumulativeHankelSingularValues = cumsum(normalizedHankelSingularValues);
        if isscalar(normalizedHankelSingularValues)
            order = struct( ...
                "OrderDiscoveryModel", orderDiscoveryModel, ...
                "HankelSingularValues", hankelSingularValues, ...
                "NormalizedHankelSingularValues", normalizedHankelSingularValues, ...
                "CumulativeHankelSingularValues", cumulativeHankelSingularValues, ...
                "EstimatedOrder", 1, ...
                "CandidateOrders", 1, ...
                "DominantGapRatio", Inf, ...
                "CapturedEnergy", 1, ...
                "OrderReductionSupported", false, ...
                "OrderSelectionReason", "N4SID selected one state; no reduction is needed.");
            return
        end

        maxGapOrder = find(cumulativeHankelSingularValues >= orderSearchCumulativeLimit, 1);
        maxGapOrder = min(maxGapOrder, numel(normalizedHankelSingularValues) - 1);
        gapRatios = normalizedHankelSingularValues(1:maxGapOrder) ./ ...
            normalizedHankelSingularValues(2:(maxGapOrder + 1));
        [dominantGapRatio, estimatedOrder] = max(gapRatios);

        reductionSupported = dominantGapRatio >= minimumElbowDropRatio;
        reason = "A dominant HSV gap supports reducing the N4SID model.";
        if ~reductionSupported
            estimatedOrder = numel(hankelSingularValues);
            reason = "No dominant HSV gap; retain all states selected by N4SID. This is not a dataset-richness failure.";
        end
        candidateMaximum = max(estimatedOrder,find(cumulativeHankelSingularValues >= orderSearchCumulativeLimit,1));

        order = struct( ...
            "OrderDiscoveryModel", orderDiscoveryModel, ...
            "HankelSingularValues", hankelSingularValues, ...
            "NormalizedHankelSingularValues", normalizedHankelSingularValues, ...
            "CumulativeHankelSingularValues", cumulativeHankelSingularValues, ...
            "EstimatedOrder", estimatedOrder, ...
            "CandidateOrders", (1:candidateMaximum).', ...
            "DominantGapRatio", dominantGapRatio, ...
            "CapturedEnergy", sum(normalizedHankelSingularValues(1:estimatedOrder)), ...
            "OrderReductionSupported", reductionSupported, ...
            "OrderSelectionReason", reason);
        end

    end

    methods (Access = private)
        function [checkTable, diagnosisTable] = check_data_sets(obj, ...
                dataSets, dataSetNames, hankelRows, bandwidthHz)
        dataSetCount = numel(dataSets);
        fprintf("\nDataset inputs are mean-centered before richness checks to remove constant operating-point offsets.\n");
        rows = repmat(obj.check_data_set( ...
            dataSets{1}, ...
            dataSetNames(1), ...
            hankelRows, ...
            bandwidthHz), ...
            dataSetCount, ...
            1);
        for dataSetIndex = 2:dataSetCount
            rows(dataSetIndex) = obj.check_data_set( ...
                dataSets{dataSetIndex}, ...
                dataSetNames(dataSetIndex), ...
                hankelRows, ...
                bandwidthHz);
        end
        resultTable = struct2table(rows, "AsArray", true);
        checkTable = resultTable(:, [ ...
            "Dataset", "Experiments", "TsSeconds", "HankelRows", ...
            "MatrixConditionNumber", "MatrixCheck", ...
            "HighFreqPowerRatioPercent", "FrequencyCheck", "OverallCheck"]);
        diagnosisTable = resultTable(:, ...
            ["Dataset", "MatrixDiagnosis", "FrequencyDiagnosis"]);
        end

        function dataSetCheck = check_data_set(obj, ...
                dataSet, dataSetName, hankelRows, bandwidthHz)
        currentData = detrend(dataSet, 0);
        [inputExperiments, sampleTimeSeconds] = obj.extract_input_experiments( ...
            currentData);
        informationMatrixCondition = obj.calculate_information_matrix_condition( ...
            inputExperiments, ...
            hankelRows, ...
            dataSetName);
        highFrequencyPowerRatioPercent = ...
            obj.calculate_high_frequency_power_ratio_percent( ...
                inputExperiments, ...
                sampleTimeSeconds, ...
                bandwidthHz);
        if informationMatrixCondition < 1e4
            matrixCheck = "PASS";
            matrixDiagnosis = "Highly conditioned; low singularity risk.";
        elseif informationMatrixCondition < 1e7
            matrixCheck = "MARGINAL";
            matrixDiagnosis = "Ill-conditioned matrix; expect lower fit accuracy.";
        else
            matrixCheck = "FAIL";
            matrixDiagnosis = "Singular information matrix risk.";
        end
        if highFrequencyPowerRatioPercent >= 5
            frequencyCheck = "PASS";
            frequencyDiagnosis = "Sufficient high-frequency excitation.";
        else
            frequencyCheck = "FAIL";
            frequencyDiagnosis = "Insufficient excitation above plant bandwidth.";
        end
        if matrixCheck == "FAIL" || frequencyCheck == "FAIL"
            overallCheck = "FAIL";
        elseif matrixCheck == "MARGINAL"
            overallCheck = "MARGINAL";
        else
            overallCheck = "PASS";
        end

        dataSetCheck = struct( ...
            "Dataset", dataSetName, ...
            "Experiments", numel(inputExperiments), ...
            "TsSeconds", sampleTimeSeconds, ...
            "HankelRows", hankelRows, ...
            "MatrixConditionNumber", informationMatrixCondition, ...
            "MatrixCheck", matrixCheck, ...
            "MatrixDiagnosis", matrixDiagnosis, ...
            "HighFreqPowerRatioPercent", highFrequencyPowerRatioPercent, ...
            "FrequencyCheck", frequencyCheck, ...
            "FrequencyDiagnosis", frequencyDiagnosis, ...
            "OverallCheck", overallCheck);
        end

        function [inputExperiments, sampleTimeSeconds] = extract_input_experiments(~, dataSet)
        inputData = dataSet.InputData;
        if iscell(inputData)
            inputExperiments = inputData(:);
        else
            inputExperiments = {inputData};
        end

        sampleTimes = dataSet.Ts;
        if iscell(sampleTimes)
            sampleTimeSeconds = sampleTimes{1};
        else
            sampleTimeSeconds = sampleTimes(1);
        end
        end

        function conditionNumber = calculate_information_matrix_condition(obj, ...
                inputExperiments, hankelRows, dataSetName)
        counts = cellfun(@(input) size(obj.as_sample_matrix(input), 1), inputExperiments);
        short = find(counts < hankelRows, 1);
        if ~isempty(short)
            error("SYSID:RichnessExperimentTooShort", ...
                "%s experiment %.0f has %.0f samples, but Hankel rows is %.0f.", ...
                dataSetName, short, counts(short), hankelRows);
        end
        matrix = DataRichnessAnalysis.input_hankel_matrix(inputExperiments, hankelRows);
        conditionNumber = cond(matrix * matrix');
        end

        function powerRatioPercent = calculate_high_frequency_power_ratio_percent(obj, ...
                inputExperiments, sampleTimeSeconds, bandwidthHz)
        bandwidthHz = max(bandwidthHz(:));
        corePower = 0;
        highFrequencyPower = 0;

        for experimentIndex = 1:numel(inputExperiments)
            input = obj.as_sample_matrix( ...
                inputExperiments{experimentIndex});

            for channelIndex = 1:size(input, 2)
                [powerSpectralDensity, frequencyVector] = ...
                    periodogram( ...
                    input(:, channelIndex), ...
                    [], ...
                    [], ...
                    1 / sampleTimeSeconds);

                coreBandMask = frequencyVector > 0 & ...
                    frequencyVector <= bandwidthHz;
                highFrequencyBandMask = ...
                    frequencyVector > bandwidthHz & ...
                    frequencyVector <= 3 * bandwidthHz;

                corePower = corePower + sum(powerSpectralDensity(coreBandMask));
                highFrequencyPower = highFrequencyPower + ...
                    sum(powerSpectralDensity(highFrequencyBandMask));
            end
        end

        if corePower > 0
            powerRatioPercent = (highFrequencyPower / corePower) * 100;
        else
            powerRatioPercent = 0;
        end
        end

        function samples = as_sample_matrix(~, samples)
        if isvector(samples)
            samples = samples(:);
        end
        end

        function print_order_verdict(~, result)
        fprintf("===================================================\n");
        fprintf("    HANKEL SINGULAR VALUE ORDER VERDICT            \n");
        fprintf("===================================================\n");
        fprintf('%s\n',result.OrderSelectionReason);
        fprintf("Estimated linear-model order: %d (not a certified nonlinear plant order)\n", result.EstimatedOrder);
        fprintf("Dominant HSV Gap Ratio: %.2fx\n", result.DominantGapRatio);
        fprintf("Cumulative HSV Fraction Retained: %.2f%%\n", 100 * result.CapturedEnergy);
        fprintf("===================================================\n");
        end

        function plot_order_diagnostic(~, result)
        figure("Name", "Deterministic Energy Drop-Off Diagnostic Map", "NumberTitle", "off");
        bar(result.HankelSingularValues, "FaceColor", [0.85 0.325 0.098]);
        set(gca, "YScale", "log");
        hold on;
        xline( ...
            result.EstimatedOrder + 0.5, ...
            "-k", ...
            "Selected Model Order: " + string(result.EstimatedOrder), ...
            "LineWidth", ...
            2, ...
            "LabelHorizontalAlignment", ...
            "right");
        title("Deterministic State Energy Drop-Off Map");
        xlabel("State Order Channel");
        ylabel("State Energy Weight (Log Scale)");
        grid on;
        end

        function print_richness_summary(~, checkTable, diagnosisTable)
        fprintf("\n===================================================\n");
        fprintf("    DATASET RICHNESS CHECK SUMMARY                 \n");
        fprintf("===================================================\n");
        disp(checkTable);

        fprintf("\n===================================================\n");
        fprintf("    DATASET RICHNESS DIAGNOSIS SUMMARY             \n");
        fprintf("===================================================\n");
        disp(diagnosisTable);
        end

    end
end
