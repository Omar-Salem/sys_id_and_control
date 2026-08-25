classdef LinearModelUncertaintyEstimator
    methods
        function result = run(obj, modelFit, controller)
        crossoverRadPerSecond = controller.TuningTarget.CrossoverRadPerSecond;
        familyBestCandidates = obj.select_family_best_candidates(modelFit.Candidates);

        fprintf("Linear model uncertainty: estimating gain spread at %.2f rad/s\n", ...
            crossoverRadPerSecond);
        gainSpread = obj.calculate_gain_spread( ...
            modelFit.BestModel, ...
            familyBestCandidates, ...
            crossoverRadPerSecond);
        result = obj.build_result( ...
            gainSpread, ...
            familyBestCandidates, ...
            crossoverRadPerSecond);

        obj.print_uncertainty_summary(result);
        end
    end

    methods (Access = private)
        function gainSpread = calculate_gain_spread( ...
                obj, bestModel, familyBestCandidates, crossoverRadPerSecond)
        nominalGain = obj.model_gain(bestModel, crossoverRadPerSecond);
        candidateCount = numel(familyBestCandidates);
        candidateNames = strings(candidateCount, 1);
        candidateGains = zeros(candidateCount, 1);
        gainRatios = zeros(candidateCount, 1);
        relativeGainErrors = zeros(candidateCount, 1);

        for candidateIndex = 1:candidateCount
            candidate = familyBestCandidates(candidateIndex);
            candidateNames(candidateIndex) = candidate.name;
            candidateGains(candidateIndex) = obj.model_gain( ...
                candidate.model, ...
                crossoverRadPerSecond);
            gainRatios(candidateIndex) = candidateGains(candidateIndex) / nominalGain;
            relativeGainErrors(candidateIndex) = abs(gainRatios(candidateIndex) - 1);
        end

        gainSpread = struct( ...
            "NominalGain", nominalGain, ...
            "CandidateNames", candidateNames, ...
            "CandidateGains", candidateGains, ...
            "GainRatios", gainRatios, ...
            "RelativeGainErrors", relativeGainErrors);
        end

        function result = build_result(~, ...
                gainSpread, familyBestCandidates, crossoverRadPerSecond)
        result = struct( ...
            "PlantGainTolerance", max(gainSpread.RelativeGainErrors), ...
            "CrossoverRadPerSecond", crossoverRadPerSecond, ...
            "NominalGain", gainSpread.NominalGain, ...
            "CandidateNames", gainSpread.CandidateNames, ...
            "CandidateGains", gainSpread.CandidateGains, ...
            "GainRatios", gainSpread.GainRatios, ...
            "RelativeGainErrors", gainSpread.RelativeGainErrors, ...
            "FamilyBestCandidates", familyBestCandidates);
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
                "At least two fitted model families are required to estimate plant gain uncertainty.");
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

        function gain = model_gain(~, model, frequencyRadPerSecond)
        frequencyResponse = freqresp(tf(model), frequencyRadPerSecond);
        gain = abs(frequencyResponse(1));

        if ~isfinite(gain) || gain <= 0
            error("ModelUncertainty:InvalidModelGain", ...
                "Model gain at the controller crossover must be finite and greater than zero.");
        end
        end

        function print_uncertainty_summary(~, result)
        fprintf("\nLinear model gain uncertainty at controller crossover:\n");
        fprintf("%28s | %14s | %12s | %12s\n", ...
            "Candidate", ...
            "Gain", ...
            "Gain Ratio", ...
            "Rel. Error");
        fprintf("%s\n", repmat('-', 1, 76));

        for candidateIndex = 1:numel(result.CandidateNames)
            fprintf("%28s | %14.5g | %12.4f | %11.2f%%\n", ...
                result.CandidateNames(candidateIndex), ...
                result.CandidateGains(candidateIndex), ...
                result.GainRatios(candidateIndex), ...
                100 * result.RelativeGainErrors(candidateIndex));
        end

        fprintf("Derived plant gain tolerance: +/-%.1f%%\n\n", ...
            100 * result.PlantGainTolerance);
        end
    end
end
