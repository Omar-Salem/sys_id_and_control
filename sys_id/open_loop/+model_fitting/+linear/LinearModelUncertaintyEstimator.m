classdef LinearModelUncertaintyEstimator
    methods
        function result = run(obj, modelFit, identification, shapingFilterOrder)
        validateattributes(shapingFilterOrder, {'numeric'}, {'scalar', 'integer', 'positive'});
        frequency = obj.identification_frequency_grid(identification);
        candidates = modelFit.FamilyFinalists;
        [~, indices] = unique([candidates.family], "stable");
        candidates = candidates(indices);
        if numel(candidates) < 2
            error("ModelUncertainty:InsufficientModelFamilies", ...
                "At least two fitted model families are required to fit an uncertainty cover.");
        end
        nominal = obj.model_response(modelFit.BestModel, frequency);
        errors = zeros(numel(frequency), numel(candidates));
        responses = zeros(1, 1, numel(frequency), numel(candidates));
        for index = 1:numel(candidates)
            response = obj.model_response(candidates(index).model, frequency);
            responses(1, 1, :, index) = response;
            errors(:, index) = abs(response - nominal) ./ max(abs(nominal), eps);
        end
        familyResponses = frd(responses, frequency, modelFit.BestModel.Ts);
        [uncertainPlant, coverInfo] = ucover(familyResponses, ...
            ss(modelFit.BestModel), shapingFilterOrder, 'InputMult');
        weight = coverInfo.W1;
        envelope = abs(reshape(freqresp(weight, frequency), [], 1));
        [worstError, position] = max(envelope);
        result = struct( ...
            "Interpretation", "ucover multiplicative cover of fitted model families over the identification band; coverage of the real plant and frequencies outside this band is not established.", ...
            "FrequencyRadPerSecond", frequency, ...
            "SupportedFrequencyMinimumRadPerSecond", frequency(1), ...
            "SupportedFrequencyMaximumRadPerSecond", frequency(end), ...
            "NyquistRadPerSecond", pi / identification.Profile.SampleTimeSeconds, ...
            "CandidateNames", [candidates.name].', "CandidateRelativeErrors", errors, ...
            "UncertainPlant", uncertainPlant, "UncertaintyWeight", weight, ...
            "RelativeErrorEnvelope", envelope, "WorstCaseRelativeError", worstError, ...
            "WorstCaseFrequencyRadPerSecond", frequency(position), ...
            "FamilyBestCandidates", candidates);
        [peakErrors, peakIndices] = max(errors, [], 1);
        fprintf("\nMultiplicative uncertainty cover over %.4g to %.4g rad/s (Nyquist %.4g rad/s):\n", ...
            frequency(1), frequency(end), result.NyquistRadPerSecond);
        fprintf("  %s\n", result.Interpretation);
        disp(table(result.CandidateNames, 100 * peakErrors.', frequency(peakIndices(:)), ...
            'VariableNames', {'Candidate', 'MaximumRelativeErrorPercent', 'FrequencyRadPerSecond'}));
        end
    end

    methods (Access = private)
        function frequency = identification_frequency_grid(~, identification)
        training = identification.Training;
        inputs = training.InputData;
        if iscell(inputs)
            count = min(cellfun(@(run) size(run, 1), inputs));
        else
            count = size(inputs, 1);
        end
        firstRun = getexp(training, 1);
        frequencyHz = (1:floor(count / 2)).' / (count * firstRun.Ts);
        frequency = 2 * pi * frequencyHz( ...
            frequencyHz <= identification.Profile.MaximumExcitationHz);
        if numel(frequency) < 2
            error("ModelUncertainty:InsufficientFrequencyRange", ...
                "Identification data must provide at least two frequency samples inside the excitation band.");
        end
        end

        function response = model_response(~, model, frequency)
        if ~isequal(size(ss(model)), [1 1])
            error("ModelUncertainty:MimoPlantUnsupported", ...
                "Multiplicative uncertainty estimation supports SISO models only.");
        end
        response = reshape(freqresp(model, frequency), [], 1);
        if any(~isfinite(response))
            error("ModelUncertainty:InvalidModelResponse", ...
                "Model response must be finite throughout the identification band.");
        end
        end
    end
end
