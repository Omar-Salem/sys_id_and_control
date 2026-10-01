classdef LinearModelUncertaintyEstimator
    methods
        function result = run(obj, modelFit, identification)
        frequencyRadPerSecond = obj.identification_frequency_grid(identification);
        familyBestCandidates = obj.select_family_best_candidates(modelFit.Candidates);

        fprintf("Linear model uncertainty: estimating model-family spread from %.2f to %.2f rad/s\n", ...
            frequencyRadPerSecond(1), ...
            frequencyRadPerSecond(end));
        uncertainty = obj.calculate_uncertainty_envelope( ...
            modelFit.BestModel, ...
            familyBestCandidates, ...
            frequencyRadPerSecond);
        result = obj.build_result( ...
            uncertainty, ...
            familyBestCandidates, ...
            frequencyRadPerSecond);

        obj.print_uncertainty_summary(result);
        end
    end

    methods (Access = private)
        function uncertainty = calculate_uncertainty_envelope( ...
                obj, bestModel, familyBestCandidates, frequencyRadPerSecond)
        nominalResponse = obj.model_response(bestModel, frequencyRadPerSecond);
        candidateCount = numel(familyBestCandidates);
        frequencyCount = numel(frequencyRadPerSecond);
        candidateNames = strings(candidateCount, 1);
        relativeErrors = zeros(frequencyCount, candidateCount);

        for candidateIndex = 1:candidateCount
            candidate = familyBestCandidates(candidateIndex);
            candidateNames(candidateIndex) = candidate.name;
            candidateResponse = obj.model_response( ...
                candidate.model, ...
                frequencyRadPerSecond);
            relativeErrors(:, candidateIndex) = ...
                abs(candidateResponse - nominalResponse) ./ ...
                max(abs(nominalResponse), eps);
        end

        relativeErrorEnvelope = max(relativeErrors, [], 2);
        [worstCaseRelativeError, worstCaseFrequencyIndex] = ...
            max(relativeErrorEnvelope);
        uncertainty = struct( ...
            "CandidateNames", candidateNames, ...
            "RelativeErrors", relativeErrors, ...
            "RelativeErrorEnvelope", relativeErrorEnvelope, ...
            "WorstCaseRelativeError", worstCaseRelativeError, ...
            "WorstCaseFrequencyIndex", worstCaseFrequencyIndex);
        end

        function result = build_result(~, ...
                uncertainty, familyBestCandidates, frequencyRadPerSecond)
        result = struct( ...
            "FrequencyRadPerSecond", frequencyRadPerSecond, ...
            "CandidateNames", uncertainty.CandidateNames, ...
            "CandidateRelativeErrors", uncertainty.RelativeErrors, ...
            "RelativeErrorEnvelope", uncertainty.RelativeErrorEnvelope, ...
            "WorstCaseRelativeError", uncertainty.WorstCaseRelativeError, ...
            "WorstCaseFrequencyRadPerSecond", ...
                frequencyRadPerSecond(uncertainty.WorstCaseFrequencyIndex), ...
            "FamilyBestCandidates", familyBestCandidates);
        end

        function frequencyRadPerSecond = identification_frequency_grid(~, identification)
        trainingInput = identification.Training.InputData;
        if iscell(trainingInput)
            sampleCounts = cellfun(@(samples) size(samples, 1), trainingInput);
            sampleCount = min(sampleCounts);
        else
            sampleCount = size(trainingInput, 1);
        end

        sampleTimes = identification.Training.Ts;
        if iscell(sampleTimes)
            sampleTimeSeconds = sampleTimes{1};
        else
            sampleTimeSeconds = sampleTimes(1);
        end

        frequencyHz = (0:floor(sampleCount / 2)).' / ...
            (sampleCount * sampleTimeSeconds);
        frequencyHz = frequencyHz( ...
            frequencyHz <= identification.Profile.MaximumExcitationHz);
        if numel(frequencyHz) >= 2
            frequencyRadPerSecond = 2 * pi * frequencyHz;
            return
        end

        error("ModelUncertainty:InsufficientFrequencyRange", ...
            "Identification data must provide at least two frequency samples inside the excitation band.");
        end

        function familyBestCandidates = select_family_best_candidates(obj, candidateRows)
        familyNames = strings(numel(candidateRows), 1);

        for candidateIndex = 1:numel(candidateRows)
            familyNames(candidateIndex) = obj.extract_candidate_family( ...
                candidateRows(candidateIndex).name);
        end

        uniqueFamilyNames = unique(familyNames, "stable");
        if numel(uniqueFamilyNames) < 2
            error("ModelUncertainty:InsufficientModelFamilies", ...
                "At least two fitted model families are required to estimate plant uncertainty.");
        end

        familyBestCandidates = repmat(candidateRows(1), numel(uniqueFamilyNames), 1);
        for familyIndex = 1:numel(uniqueFamilyNames)
            matchIndex = find(familyNames == uniqueFamilyNames(familyIndex), 1);
            familyBestCandidates(familyIndex) = candidateRows(matchIndex);
        end
        end

        function familyName = extract_candidate_family(~, candidateName)
        nameParts = split(string(candidateName));
        familyName = nameParts(1);
        end

        function response = model_response(~, model, frequencyRadPerSecond)
        [outputCount, inputCount] = size(ss(model));
        if outputCount ~= 1 || inputCount ~= 1
            error("ModelUncertainty:MimoPlantUnsupported", ...
                "Linear model uncertainty supports SISO plants only; model has %.0f outputs and %.0f inputs.", ...
                outputCount, ...
                inputCount);
        end

        response = squeeze(freqresp(tf(model), frequencyRadPerSecond));
        response = response(:);

        if any(~isfinite(response))
            error("ModelUncertainty:InvalidModelResponse", ...
                "Model frequency response must be finite throughout the identification band.");
        end
        end

        function print_uncertainty_summary(~, result)
        fprintf("\nLinear model uncertainty across the identified frequency band:\n");
        fprintf("%28s | %18s | %18s\n", ...
            "Candidate", ...
            "Maximum Rel. Error", ...
            "Frequency (rad/s)");
        fprintf("%s\n", repmat('-', 1, 70));

        for candidateIndex = 1:numel(result.CandidateNames)
            [candidateMaximumError, frequencyIndex] = max( ...
                result.CandidateRelativeErrors(:, candidateIndex));
            fprintf("%28s | %17.2f%% | %18s\n", ...
                result.CandidateNames(candidateIndex), ...
                100 * candidateMaximumError, ...
                reporting.NumberText.format_readably( ...
                result.FrequencyRadPerSecond(frequencyIndex)));
        end

        fprintf("Worst-case relative model error: %.1f%% at %s rad/s\n\n", ...
            100 * result.WorstCaseRelativeError, ...
            reporting.NumberText.format_readably( ...
            result.WorstCaseFrequencyRadPerSecond));
        end
    end
end
