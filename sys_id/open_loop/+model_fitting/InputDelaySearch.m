classdef InputDelaySearch
    methods (Static)
        function evidence = plan(dynamics, training, modelOrders, maximumDelaySeconds)
        firstExperiment = getexp(training, 1);
        sampleTimeSeconds = firstExperiment.Ts;
        probeSamples = model_fitting.InputDelaySearch.from_dynamics(dynamics, sampleTimeSeconds);
        validateattributes(maximumDelaySeconds, {'numeric'}, {'scalar','finite','nonnegative'});
        modelOrder = max(modelOrders);
        validateattributes(modelOrder, {'numeric'}, {'scalar','integer','positive'});
        maximumDelay = ceil(maximumDelaySeconds / sampleTimeSeconds);
        assert(all(probeSamples <= maximumDelay), 'InputDelaySearch:PolicyHorizonTooShort', ...
            'The policy delay-search horizon must cover the measured delay evidence.');
        experimentCount = numel(training.ExperimentName);
        inputCount = size(firstExperiment.InputData, 2);
        outputCount = size(firstExperiment.OutputData, 2);
        trainingSamples = zeros(experimentCount, outputCount, inputCount);
        for experimentIndex = 1:experimentCount
            experiment = getexp(training, experimentIndex);
            assert(experiment.Ts == sampleTimeSeconds, 'InputDelaySearch:SampleTimeMismatch', ...
                'Training experiments must share the identification sample time.');
            for output = 1:outputCount
                data = iddata(experiment.OutputData(:, output), experiment.InputData, sampleTimeSeconds);
                estimates = delayest(data, modelOrder, modelOrder, 0, maximumDelay, ...
                    (maximumDelay + 1)^inputCount);
                trainingSamples(experimentIndex, output, :) = reshape(estimates, 1, 1, inputCount);
            end
        end
        trainingSeeds = unique(trainingSamples(:).');
        neighbours = [trainingSeeds - 1, trainingSeeds, trainingSeeds + 1];
        neighbours = neighbours(neighbours >= 0 & neighbours <= maximumDelay);
        samples = unique([0, probeSamples, neighbours, maximumDelay]);
        evidence = struct('Samples', samples, 'ProbeSamples', probeSamples, ...
            'TrainingDelaySamples', trainingSamples, 'TrainingModelOrder', modelOrder, ...
            'MaximumDelaySamples', maximumDelay, 'SampleTimeSeconds', sampleTimeSeconds, ...
            'MaximumDelaySeconds', maximumDelaySeconds);
        end

        function matrices = channel_candidates(samples,ny,nu)
        samples=unique(samples);
        matrices=cell(numel(samples),1);
        for index=1:numel(samples)
            matrices{index}=repmat(samples(index),ny,nu);
        end
        end

        function pending=refine_channels(searched,preferred,maximum)
        pending=cell(0,1);
        for index=1:numel(preferred)
            center=preferred{index};
            for path=1:numel(center)
                values=unique(cellfun(@(matrix) matrix(path),searched));
                probes=model_fitting.InputDelaySearch.refine(values,center(path));
                for value=probes(probes>=0 & probes<=maximum)
                    matrix=center;matrix(path)=value;
                    if ~any(cellfun(@(seen)isequal(seen,matrix),[searched;pending]))
                        pending{end+1,1}=matrix; %#ok<AGROW>
                    end
                end
            end
        end
        end

        function samples = from_dynamics(dynamics, sampleTimeSeconds)
        validateattributes(sampleTimeSeconds, {'numeric'}, {'scalar','finite','positive'});
        lower = dynamics.InputDelayLowerConfidence;
        upper = dynamics.InputDelayUpperConfidence;
        validateattributes(lower, {'numeric'}, {'scalar','finite','nonnegative'});
        validateattributes(upper, {'numeric'}, {'scalar','finite','>=',lower});
        validateattributes(dynamics.InputDelay, {'numeric'}, {'scalar','finite','>=',lower,'<=',upper});
        % Form probe seeds from sample-delay bins intersecting its confidence interval.
        % Half a sample accounts for nearest-grid quantization, not extra fit uncertainty.
        lowerBin = lower/sampleTimeSeconds-.5;
        upperBin = upper/sampleTimeSeconds+.5;
        roundingTolerance = 16*eps(max([1,abs(lowerBin),abs(upperBin)]));
        first = max(0, ceil(lowerBin-roundingTolerance));
        last = max(first, floor(upperBin+roundingTolerance));
        % Search the estimate and adjacent samples, plus uncertainty endpoints.
        % At most five probe seeds; training evidence is added separately.
        center = round(dynamics.InputDelay/sampleTimeSeconds);
        local = min(last,max(first,center+(-1:1)));
        samples = unique([first,local,last]);
        end

        function samples = refine(searched, preferred)
        searched = sort(unique(searched));
        samples = [];
        for center = unique(preferred)
            index = find(searched == center, 1);
            left = searched(max(1, index - 1));
            right = searched(min(numel(searched), index + 1));
            samples = [samples, center - 1, center + 1, ...
                floor((left + center) / 2), ceil((center + right) / 2)]; %#ok<AGROW>
        end
        samples = setdiff(samples(samples >= searched(1) & samples <= searched(end)), searched);
        end

        function atBoundary = report_boundary(selected, searched)
        bounds = [min(searched), max(searched)];
        atBoundary = ismember(selected, bounds);
        if ~atBoundary, return; end
        fprintf('Selected delay %d samples is at the plant-response search boundary [%d, %d].\n', ...
            selected, bounds(1), bounds(2));
        if bounds(1) < bounds(2) && selected > 0
            warning('ModelFit:DelaySearchBoundary', ...
                'Selected delay is at a plant-response search boundary; the best delay may lie outside the searched interval.');
        end
        end

    end
end
