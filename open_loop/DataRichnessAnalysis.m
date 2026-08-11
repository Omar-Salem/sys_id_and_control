classdef DataRichnessAnalysis
    methods
        function result = run(obj, identification, systemDynamics)
        training = identification.Training;
        validation = identification.Validation;
        extrapolation = identification.Extrapolation;

        order = obj.discover_order(training);
        hankelRows = 2 * order.EstimatedOrder;
        [checkTable, diagnosisTable] = obj.check_data_sets( ...
            {training, validation, extrapolation}, ...
            ["Training Data"; "Validation Data"; "Extrapolation Data"], ...
            hankelRows, ...
            systemDynamics.BandwidthHz);

        result = struct( ...
            "HighOrderModel", order.HighOrderModel, ...
            "HankelSingularValues", order.HankelSingularValues, ...
            "NormalizedHankelSingularValues", order.NormalizedHankelSingularValues, ...
            "CumulativeHankelSingularValues", order.CumulativeHankelSingularValues, ...
            "EstimatedOrder", order.EstimatedOrder, ...
            "DominantGapRatio", order.DominantGapRatio, ...
            "CapturedEnergy", order.CapturedEnergy, ...
            "HankelRows", hankelRows, ...
            "CheckTable", checkTable, ...
            "DiagnosisTable", diagnosisTable);

        obj.print_order_verdict(result);
        obj.plot_order_diagnostic(result);
        obj.print_richness_summary(checkTable, diagnosisTable);
        end
    end

    methods (Access = private)
        function order = discover_order(~, training)
        maximumTestOrder = 15;
        orderSearchCumulativeLimit = 0.95;
        minimumElbowDropRatio = 2.0;
        options = n4sidOptions("EnforceStability", true, "Display", "off");
        highOrderModel = n4sid( ...
            training, ...
            maximumTestOrder, ...
            "Feedthrough", ...
            false, ...
            options);
        hankelSingularValues = hsvd(highOrderModel);
        hankelSingularValues = hankelSingularValues(:);

        if any(~isfinite(hankelSingularValues)) || sum(hankelSingularValues) <= eps
            error("SYSID:HankelSingularValueFailed", ...
                "HSV order discovery failed because the Hankel singular values are not usable.");
        end

        normalizedHankelSingularValues = hankelSingularValues / sum(hankelSingularValues);
        cumulativeHankelSingularValues = cumsum(normalizedHankelSingularValues);
        maxGapOrder = find(cumulativeHankelSingularValues >= orderSearchCumulativeLimit, 1);
        maxGapOrder = min(maxGapOrder, numel(normalizedHankelSingularValues) - 1);
        gapRatios = normalizedHankelSingularValues(1:maxGapOrder) ./ ...
            normalizedHankelSingularValues(2:(maxGapOrder + 1));
        [dominantGapRatio, estimatedOrder] = max(gapRatios);

        if dominantGapRatio < minimumElbowDropRatio
            error("SYSID:HankelElbowNotFound", ...
                "HSV order discovery failed because no dominant Hankel singular value elbow was found.");
        end

        order = struct( ...
            "HighOrderModel", highOrderModel, ...
            "HankelSingularValues", hankelSingularValues, ...
            "NormalizedHankelSingularValues", normalizedHankelSingularValues, ...
            "CumulativeHankelSingularValues", cumulativeHankelSingularValues, ...
            "EstimatedOrder", estimatedOrder, ...
            "DominantGapRatio", dominantGapRatio, ...
            "CapturedEnergy", sum(normalizedHankelSingularValues(1:estimatedOrder)));
        end

        function [checkTable, diagnosisTable] = check_data_sets(obj, ...
                dataSets, dataSetNames, hankelRows, bandwidthHz)
        dataSetCount = numel(dataSets);
        experimentCounts = zeros(dataSetCount, 1);
        sampleTimesSeconds = zeros(dataSetCount, 1);
        informationMatrixConditions = zeros(dataSetCount, 1);
        matrixChecks = strings(dataSetCount, 1);
        matrixDiagnoses = strings(dataSetCount, 1);
        highFrequencyPowerRatiosPercent = zeros(dataSetCount, 1);
        frequencyChecks = strings(dataSetCount, 1);
        frequencyDiagnoses = strings(dataSetCount, 1);
        overallChecks = strings(dataSetCount, 1);

        fprintf("\nDataset inputs are detrended before richness checks to remove DC operating offsets.\n");

        for dataSetIndex = 1:dataSetCount
            currentData = detrend(dataSets{dataSetIndex}, 0);
            [inputExperiments, sampleTimeSeconds] = obj.extract_input_experiments(currentData);

            experimentCounts(dataSetIndex) = numel(inputExperiments);
            sampleTimesSeconds(dataSetIndex) = sampleTimeSeconds;

            informationMatrixConditions(dataSetIndex) = ...
                obj.calculate_information_matrix_condition( ...
                    inputExperiments, ...
                    hankelRows, ...
                    dataSetNames(dataSetIndex));
            [matrixChecks(dataSetIndex), matrixDiagnoses(dataSetIndex)] = ...
                obj.classify_information_matrix_condition( ...
                    informationMatrixConditions(dataSetIndex));

            highFrequencyPowerRatiosPercent(dataSetIndex) = ...
                obj.calculate_high_frequency_power_ratio_percent( ...
                    inputExperiments, ...
                    sampleTimeSeconds, ...
                    bandwidthHz);
            [frequencyChecks(dataSetIndex), frequencyDiagnoses(dataSetIndex)] = ...
                obj.classify_high_frequency_power_ratio( ...
                    highFrequencyPowerRatiosPercent(dataSetIndex));

            overallChecks(dataSetIndex) = obj.classify_overall_richness( ...
                matrixChecks(dataSetIndex), ...
                frequencyChecks(dataSetIndex));
        end

        checkTable = table( ...
            dataSetNames, ...
            experimentCounts, ...
            sampleTimesSeconds, ...
            repmat(hankelRows, dataSetCount, 1), ...
            informationMatrixConditions, ...
            matrixChecks, ...
            highFrequencyPowerRatiosPercent, ...
            frequencyChecks, ...
            overallChecks, ...
            'VariableNames', { ...
                'Dataset', ...
                'Experiments', ...
                'TsSeconds', ...
                'HankelRows', ...
                'MatrixConditionNumber', ...
                'MatrixCheck', ...
                'HighFreqPowerRatioPercent', ...
                'FrequencyCheck', ...
                'OverallCheck'});

        diagnosisTable = table( ...
            dataSetNames, ...
            matrixDiagnoses, ...
            frequencyDiagnoses, ...
            'VariableNames', { ...
                'Dataset', ...
                'MatrixDiagnosis', ...
                'FrequencyDiagnosis'});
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

        function conditionNumber = calculate_information_matrix_condition(~, ...
                inputExperiments, hankelRows, dataSetName)
        hankelBlocks = cell(numel(inputExperiments), 1);

        for experimentIndex = 1:numel(inputExperiments)
            input = double(inputExperiments{experimentIndex}(:));
            if numel(input) < hankelRows
                error("SYSID:RichnessExperimentTooShort", ...
                    "%s experiment %.0f has %.0f samples, but Hankel rows is %.0f.", ...
                    dataSetName, ...
                    experimentIndex, ...
                    numel(input), ...
                    hankelRows);
            end

            hankelBlocks{experimentIndex} = hankel(input(1:hankelRows), input(hankelRows:end));
        end

        informationMatrix = [hankelBlocks{:}];
        conditionNumber = cond(informationMatrix * informationMatrix');
        end

        function [check, diagnosis] = classify_information_matrix_condition(~, conditionNumber)
        if conditionNumber < 1e4
            check = "PASS";
            diagnosis = "Highly conditioned; low singularity risk.";
        elseif conditionNumber < 1e7
            check = "MARGINAL";
            diagnosis = "Ill-conditioned matrix; expect lower fit accuracy.";
        else
            check = "FAIL";
            diagnosis = "Singular information matrix risk; System ID algorithms may break.";
        end
        end

        function powerRatioPercent = calculate_high_frequency_power_ratio_percent(~, ...
                inputExperiments, sampleTimeSeconds, bandwidthHz)
        corePower = 0;
        highFrequencyPower = 0;

        for experimentIndex = 1:numel(inputExperiments)
            input = double(inputExperiments{experimentIndex}(:));
            [powerSpectralDensity, frequencyVector] = ...
                periodogram(input, [], [], 1 / sampleTimeSeconds);

            coreBandMask = frequencyVector > 0 & frequencyVector <= bandwidthHz;
            highFrequencyBandMask = ...
                frequencyVector > bandwidthHz & frequencyVector <= 3 * bandwidthHz;

            corePower = corePower + sum(powerSpectralDensity(coreBandMask));
            highFrequencyPower = ...
                highFrequencyPower + sum(powerSpectralDensity(highFrequencyBandMask));
        end

        if corePower > 0
            powerRatioPercent = (highFrequencyPower / corePower) * 100;
        else
            powerRatioPercent = 0;
        end
        end

        function [check, diagnosis] = classify_high_frequency_power_ratio(~, powerRatioPercent)
        if powerRatioPercent >= 5.0
            check = "PASS";
            diagnosis = "Sufficient high-frequency excitation tails.";
        else
            check = "FAIL";
            diagnosis = "Input is too sluggish; dynamic high-frequency sweeps are missing.";
        end
        end

        function overallCheck = classify_overall_richness(~, matrixCheck, frequencyCheck)
        if matrixCheck == "FAIL" || frequencyCheck == "FAIL"
            overallCheck = "FAIL";
        elseif matrixCheck == "MARGINAL" || frequencyCheck == "MARGINAL"
            overallCheck = "MARGINAL";
        else
            overallCheck = "PASS";
        end
        end

        function print_order_verdict(~, result)
        fprintf("===================================================\n");
        fprintf("    HANKEL SINGULAR VALUE ORDER VERDICT            \n");
        fprintf("===================================================\n");
        fprintf("SUCCESS: Identified a parsimonious system-order candidate.\n");
        fprintf("Discovered Plant Order: %d\n", result.EstimatedOrder);
        fprintf("Dominant HSV Gap Ratio: %.2fx\n", result.DominantGapRatio);
        fprintf("Total Cumulative Energy Captured: %.2f%%\n", 100 * result.CapturedEnergy);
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
            "Discovered Order Cutoff: " + string(result.EstimatedOrder), ...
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
