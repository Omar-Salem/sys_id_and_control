classdef DataRichnessAnalysis
    methods
        function result = run(obj, identification, systemDynamics)
        training = identification.Training;
        validation = identification.Validation;
        extrapolation = identification.Extrapolation;

        DataRichnessAnalysis.require_variable_inputs(training);
        order = obj.discover_order(training);
        requiredOrder = 2 * max(order.CandidateOrders);
        [checkTable, diagnosisTable] = obj.check_data_sets( ...
            {training, validation, extrapolation}, ...
            ["Training Data"; "Validation Data"; "Extrapolation Data"], ...
            requiredOrder, ...
            systemDynamics.BandwidthHz);

        result = struct( ...
            "OrderDiscoveryModel", order.OrderDiscoveryModel, ...
            "HankelSingularValues", order.HankelSingularValues, ...
            "OrderReduction", order.OrderReduction, ...
            "ReducedOrderModel", order.ReducedOrderModel, ...
            "OriginalOrder", order.OriginalOrder, ...
            "MaximumEnergyLoss", order.MaximumEnergyLoss, ...
            "EstimatedOrder", order.EstimatedOrder, ...
            "CandidateOrders", order.CandidateOrders, ...
            "OrderReductionSupported", order.OrderReductionSupported, ...
            "OrderSelectionReason", order.OrderSelectionReason, ...
            "RequiredExcitationOrder", requiredOrder, ...
            "CheckTable", checkTable, ...
            "DiagnosisTable", diagnosisTable);

        obj.print_order_verdict(result);
        reductionFigure = figure('Name', 'Model Order Reduction', 'NumberTitle', 'off');
        view(result.OrderReduction, Parent=reductionFigure);
        obj.print_richness_summary(checkTable, diagnosisTable);
        end
    end

    methods
        function result=assess_inputs(obj,identification,dynamics,requiredOrder)
        validateattributes(requiredOrder,{'numeric'},{'scalar','integer','positive','finite'});
        DataRichnessAnalysis.require_variable_inputs(identification.Training);
        [checks,diagnosis]=obj.check_data_sets( ...
            {identification.Training,identification.Validation,identification.Extrapolation}, ...
            ["Training Data";"Validation Data";"Extrapolation Data"],requiredOrder,dynamics.BandwidthHz);
        result=struct('RequiredExcitationOrder',requiredOrder,'CheckTable',checks,'DiagnosisTable',diagnosis, ...
            'Interpretation',"Input excitation for the declared nonlinear regressor history; no linear order model was fitted");
        obj.print_richness_summary(checks,diagnosis);
        end
    end

    methods (Static)
        function require_usable(result)
        if any(result.CheckTable.OverallCheck == "FAIL")
            error('SYSID:InsufficientRichness', ...
                'Dataset richness failed. Review richness.CheckTable and richness.DiagnosisTable before fitting.');
        end
        end

        function result = input_excitation(data, requiredOrder)
        validateattributes(requiredOrder, {'numeric'}, {'scalar','integer','positive'});
        centered = detrend(data, 0);
        [degrees, testedOrder] = pexcit(centered, requiredOrder);
        result = struct('Degrees', degrees, 'MaximumTestedOrder', testedOrder, ...
            'ExcitationPassed', all(degrees >= requiredOrder), ...
            'JointInputFullRank', true, 'JointInputConditionNumber', NaN);
        % pexcit tests individual inputs only; retain a joint test for MIMO.
        if size(centered, 'nu') > 1
            inputs = centered.InputData;
            if ~iscell(inputs), inputs = {inputs}; end
            if any(cellfun(@(u) size(u, 1), inputs) < requiredOrder)
                result.JointInputFullRank = false;
                result.JointInputConditionNumber = Inf;
                return
            end
            matrix = DataRichnessAnalysis.input_hankel_matrix(inputs, requiredOrder);
            result.JointInputFullRank = rank(matrix) == size(matrix, 1);
            % Avoid forming normal equations, which square the condition number.
            result.JointInputConditionNumber = cond(matrix);
            if ~result.JointInputFullRank
                result.JointInputConditionNumber = Inf;
            end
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
        order = DataRichnessAnalysis.select_order(orderDiscoveryModel);
        end
    end

    methods (Static)
        function result = select_order(model)
        maximumEnergyLoss = .05;
        reduction = process(reducespec(ss(model), "balanced"));
        singularValues = reduction.Sigma;
        if isempty(singularValues) || any(~isfinite(singularValues)) || ...
                any(singularValues < 0) || ~any(singularValues > 0)
            error("SYSID:HankelSingularValueFailed", ...
                "The order-discovery model has no usable finite Hankel singular values.");
        end
        reduced = getrom(reduction, MaxLoss=maximumEnergyLoss);
        originalOrder = order(model);
        reducedOrder = order(reduced);
        result = struct( ...
            "OrderDiscoveryModel", model, ...
            "OrderReduction", reduction, ...
            "ReducedOrderModel", reduced, ...
            "HankelSingularValues", singularValues, ...
            "OriginalOrder", originalOrder, ...
            "MaximumEnergyLoss", maximumEnergyLoss, ...
            "EstimatedOrder", reducedOrder, ...
            "CandidateOrders", (1:originalOrder).', ...
            "OrderReductionSupported", reducedOrder < originalOrder, ...
            "OrderSelectionReason", "Native balanced reduction limits neglected state energy to 5%. " + ...
                "The full N4SID order range remains available for candidate validation.");
        end
    end

    methods (Access = private)
        function [checkTable, diagnosisTable] = check_data_sets(obj, ...
                dataSets, dataSetNames, requiredOrder, bandwidthHz)
        dataSetCount = numel(dataSets);
        fprintf("\nDataset inputs are mean-centered before richness checks to remove constant operating-point offsets.\n");
        rows = repmat(obj.check_data_set( ...
            dataSets{1}, ...
            dataSetNames(1), ...
            requiredOrder, ...
            bandwidthHz), ...
            dataSetCount, ...
            1);
        for dataSetIndex = 2:dataSetCount
            rows(dataSetIndex) = obj.check_data_set( ...
                dataSets{dataSetIndex}, ...
                dataSetNames(dataSetIndex), ...
                requiredOrder, ...
                bandwidthHz);
        end
        resultTable = struct2table(rows, "AsArray", true);
        checkTable = resultTable(:, [ ...
            "Dataset", "Experiments", "TsSeconds", "RequiredExcitationOrder", ...
            "ExcitationDegrees", "MaximumTestedOrder", "ExcitationCheck", ...
            "JointInputConditionNumber", "JointInputCheck", ...
            "HighFreqPowerRatioPercent", "FrequencyCheck", "OverallCheck"]);
        diagnosisTable = resultTable(:, ...
            ["Dataset", "ExcitationDiagnosis", "JointInputDiagnosis", "FrequencyDiagnosis"]);
        end

        function dataSetCheck = check_data_set(obj, ...
                dataSet, dataSetName, requiredOrder, bandwidthHz)
        currentData = detrend(dataSet, 0);
        [inputExperiments, sampleTimeSeconds] = obj.extract_input_experiments( ...
            currentData);
        excitation = DataRichnessAnalysis.input_excitation(dataSet, requiredOrder);
        excitationCheck = "PASS";
        excitationDiagnosis = "pexcit reaches the required order for every input.";
        if ~excitation.ExcitationPassed
            excitationCheck = "FAIL";
            excitationDiagnosis = "pexcit does not reach the required order for every input.";
        end
        highFrequencyPowerRatioPercent = ...
            obj.calculate_high_frequency_power_ratio_percent( ...
                inputExperiments, ...
                sampleTimeSeconds, ...
                bandwidthHz);
        jointCheck = "NOT_APPLICABLE";
        jointDiagnosis = "Single input; no joint-input test is needed.";
        if size(dataSet, 'nu') > 1
            % These are square roots of the previous normal-matrix limits.
            if excitation.JointInputFullRank && excitation.JointInputConditionNumber < sqrt(1e4)
                jointCheck = "PASS";
                jointDiagnosis = "Joint inputs are independent and well conditioned.";
            elseif excitation.JointInputFullRank && excitation.JointInputConditionNumber < sqrt(1e7)
                jointCheck = "MARGINAL";
                jointDiagnosis = "Joint inputs are poorly conditioned.";
            else
                jointCheck = "FAIL";
                jointDiagnosis = "Joint inputs are rank deficient or ill conditioned.";
            end
        end
        if highFrequencyPowerRatioPercent >= 5
            frequencyCheck = "PASS";
            frequencyDiagnosis = "Sufficient high-frequency excitation.";
        else
            frequencyCheck = "FAIL";
            frequencyDiagnosis = "Insufficient excitation above plant bandwidth.";
        end
        if excitationCheck == "FAIL" || jointCheck == "FAIL" || frequencyCheck == "FAIL"
            overallCheck = "FAIL";
        elseif jointCheck == "MARGINAL"
            overallCheck = "MARGINAL";
        else
            overallCheck = "PASS";
        end

        dataSetCheck = struct( ...
            "Dataset", dataSetName, ...
            "Experiments", numel(inputExperiments), ...
            "TsSeconds", sampleTimeSeconds, ...
            "RequiredExcitationOrder", requiredOrder, ...
            "ExcitationDegrees", {excitation.Degrees}, ...
            "MaximumTestedOrder", {excitation.MaximumTestedOrder}, ...
            "ExcitationCheck", excitationCheck, ...
            "ExcitationDiagnosis", excitationDiagnosis, ...
            "JointInputConditionNumber", excitation.JointInputConditionNumber, ...
            "JointInputCheck", jointCheck, ...
            "JointInputDiagnosis", jointDiagnosis, ...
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
        fprintf("Original N4SID order: %d; maximum neglected state energy: %.2f%%\n", ...
            result.OriginalOrder, 100 * result.MaximumEnergyLoss);
        fprintf("===================================================\n");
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
    methods (Static, Access=private)
        function require_variable_inputs(training)
        inputs=cell(numel(training.ExperimentName),1);
        for index=1:numel(inputs)
            experiment=getexp(training,index);
            inputs{index}=experiment.InputData;
        end
        input=vertcat(inputs{:});
        inputScales=std(input,0,1);
        resolved=inputScales>sqrt(eps)*max(1,max(abs(input),[],1));
        assert(all(resolved),'SYSID:UnresolvedModelInput', ...
            'Recorded model inputs lack resolved variation: %s. Acquire sufficient excitation before fitting.', ...
            strjoin(string(training.InputName(~resolved)),', '));
        end
    end

end
