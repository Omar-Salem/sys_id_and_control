classdef MeasurementFilterDesigner
    properties (Access = private)
        Strategies
    end

    properties (Constant, Access = private)
        MaximumPhaseDistortionDegrees = 10
        MaximumMagnitudeLossDb = 0.5
        MaximumCleanNoiseRatio = 0.05
        NyquistGuardFraction = 0.90
        FrequencyGridSize = 300
        LowPassCandidateCount = 160
        HighPassCandidateCount = 80
        MaximumNotchCandidateCount = 5
    end

    methods
        function obj = MeasurementFilterDesigner(strategies)
        arguments
            strategies = measurement_filtering.MeasurementFilterDesigner.default_strategies()
        end
        obj.Strategies = strategies;
        end

        function result = run(obj, cfg, noiseProfile, systemDynamics)
        obj.validate_inputs(noiseProfile, systemDynamics);
        context = obj.build_context(cfg, noiseProfile, systemDynamics);
        candidates = obj.generate_candidates(context);
        candidates = obj.evaluate_candidates(candidates, noiseProfile, context);
        selected = obj.select_candidate(candidates, noiseProfile);

        result = struct( ...
            "FilterStrategy", selected.Strategy, ...
            "FilterType", selected.Name, ...
            "ImplementationKind", selected.ImplementationKind, ...
            "SecondOrderSections", selected.Sections, ...
            "SampleRateHz", context.SampleRateHz, ...
            "FittedPlantBandwidthHz", double(systemDynamics.BandwidthHz), ...
            "BandwidthUpperConfidenceHz", ...
                double(systemDynamics.BandwidthUpperConfidenceHz), ...
            "UsefulFrequencyBandHz", context.UsefulFrequencyBandHz, ...
            "UnfilteredNoiseRms", noiseProfile.Metrics.RmsNoiseP95, ...
            "PredictedFilteredNoiseRms", selected.PredictedNoiseRms, ...
            "PredictedNoiseRatio", selected.PredictedNoiseRatio, ...
            "MaximumMagnitudeLossDb", obj.MaximumMagnitudeLossDb, ...
            "MaximumPhaseDistortionDegrees", ...
                obj.MaximumPhaseDistortionDegrees, ...
            "MaximumCleanNoiseRatio", obj.MaximumCleanNoiseRatio, ...
            "WorstUsefulBandMagnitudeDb", ...
                selected.WorstUsefulBandMagnitudeDb, ...
            "WorstUsefulBandPhaseDegrees", ...
                selected.WorstUsefulBandPhaseDegrees, ...
            "CandidateTable", struct2table(candidates, "AsArray", true), ...
            "FilterIsFeasible", selected.PredictedNoiseRatio <= ...
                obj.MaximumCleanNoiseRatio);
        obj.print_summary(result);
        obj.plot_design(result, noiseProfile, ...
            config.SignalConfig.primary_output_units(cfg));
        end
    end

    methods (Access = private)
        function context = build_context(obj, cfg, noiseProfile, systemDynamics)
        sampleRateHz = double(cfg.mcu.sampleRateHz);
        context = struct( ...
            "SampleRateHz", sampleRateHz, ...
            "UsefulFrequencyBandHz", obj.resolve_useful_band( ...
                systemDynamics, sampleRateHz), ...
            "Spectrum", noiseProfile.Spectrum, ...
            "NyquistGuardFraction", obj.NyquistGuardFraction, ...
            "LowPassCandidateCount", obj.LowPassCandidateCount, ...
            "HighPassCandidateCount", obj.HighPassCandidateCount, ...
            "MaximumNotchCandidateCount", obj.MaximumNotchCandidateCount);
        end

        function candidates = generate_candidates(obj, context)
        candidates = measurement_filtering.MeasurementFilterCandidate.empty();
        for strategyIndex = 1:numel(obj.Strategies)
            strategyCandidates = obj.Strategies{strategyIndex}.generate(context);
            candidates = [candidates; strategyCandidates(:)]; %#ok<AGROW>
        end
        if isempty(candidates)
            error("MeasurementFilter:NoCandidates", ...
                "No registered filter strategy generated a candidate.");
        end
        end

        function candidates = evaluate_candidates(obj, candidates, ...
                noiseProfile, context)
        usefulFrequencyHz = linspace( ...
            context.UsefulFrequencyBandHz(1), ...
            context.UsefulFrequencyBandHz(2), ...
            obj.FrequencyGridSize).';
        responseSpan = noiseProfile.Metrics.ResponseSpan;

        for candidateIndex = 1:numel(candidates)
            sections = candidates(candidateIndex).Sections;
            usefulResponse = measurement_filtering.DigitalFilterMath.frequency_response( ...
                sections, usefulFrequencyHz, context.SampleRateHz);
            magnitudeDb = 20 * log10(max(abs(usefulResponse), realmin));
            phaseDegrees = abs(rad2deg(unwrap(angle(usefulResponse))));
            [filteredNoiseRms, filteredNoiseRatio] = ...
                obj.filtered_noise_metrics( ...
                sections, noiseProfile, responseSpan);
            candidates(candidateIndex).PredictedNoiseRms = filteredNoiseRms;
            candidates(candidateIndex).PredictedNoiseRatio = filteredNoiseRatio;
            candidates(candidateIndex).WorstUsefulBandMagnitudeDb = min(magnitudeDb);
            candidates(candidateIndex).WorstUsefulBandPhaseDegrees = max(phaseDegrees);
            candidates(candidateIndex).DynamicsPreserved = ...
                min(magnitudeDb) >= -obj.MaximumMagnitudeLossDb && ...
                max(phaseDegrees) <= obj.MaximumPhaseDistortionDegrees;
        end
        end

        function selected = select_candidate(obj, candidates, noiseProfile)
        if noiseProfile.SignalIsClean
            bypassIndex = find([candidates.Strategy] == "bypass", 1);
            selected = candidates(bypassIndex);
            return
        end
        feasible = [candidates.DynamicsPreserved] & ...
            [candidates.PredictedNoiseRatio] <= obj.MaximumCleanNoiseRatio;
        if ~any(feasible)
            error("MeasurementFilter:NoFeasibleFilter", ...
                "No registered filter strategy both cleans the measured noise and preserves the useful dynamics.");
        end
        feasibleIndices = find(feasible);
        phaseDistortion = [candidates(feasibleIndices).WorstUsefulBandPhaseDegrees];
        magnitudeDistortion = abs( ...
            [candidates(feasibleIndices).WorstUsefulBandMagnitudeDb]);
        [~, bestLocalIndex] = min(phaseDistortion + magnitudeDistortion);
        selected = candidates(feasibleIndices(bestLocalIndex));
        end

        function [rmsNoiseP95, noiseRatio] = filtered_noise_metrics( ...
                ~, sections, noiseProfile, responseSpan)
        filteredOutput = measurement_filtering.DigitalFilterMath.apply_sections( ...
            sections, noiseProfile.MeasuredOutput);
        segmentStats = noiseProfile.SegmentStats;
        robustSigmas = zeros(numel(segmentStats), 1);
        rmsNoises = zeros(numel(segmentStats), 1);
        for segmentIndex = 1:numel(segmentStats)
            indices = segmentStats(segmentIndex).SteadyStartIndex: ...
                segmentStats(segmentIndex).SteadyEndIndex;
            residual = detrend(filteredOutput(indices), 1);
            robustSigmas(segmentIndex) = 1.4826 * ...
                median(abs(residual - median(residual)));
            rmsNoises(segmentIndex) = rms(residual);
        end
        rmsNoiseP95 = prctile(rmsNoises, 95);
        noiseBand = noiseProfile.Metrics.NoiseBandSigmaMultiplier * ...
            max(robustSigmas);
        noiseRatio = max( ...
            signals.RunData.calculate_safe_ratio(noiseBand, responseSpan), ...
            signals.RunData.calculate_safe_ratio(rmsNoiseP95, responseSpan));
        end

        function usefulBandHz = resolve_useful_band(obj, ...
                systemDynamics, sampleRateHz)
        fieldNames = string(fieldnames(systemDynamics));
        if any(fieldNames == "UsefulFrequencyBandHz")
            usefulBandHz = double(systemDynamics.UsefulFrequencyBandHz(:)).';
        else
            protectedBandwidthHz = min( ...
                double(systemDynamics.BandwidthUpperConfidenceHz), ...
                obj.NyquistGuardFraction * sampleRateHz / 2);
            usefulBandHz = [0, protectedBandwidthHz];
        end
        if numel(usefulBandHz) ~= 2 || any(~isfinite(usefulBandHz)) || ...
                usefulBandHz(1) < 0 || usefulBandHz(2) <= usefulBandHz(1)
            error("MeasurementFilter:InvalidUsefulBand", ...
                "Useful frequency band must contain two increasing nonnegative frequencies.");
        end
        end

        function validate_inputs(~, noiseProfile, systemDynamics)
        missingNoiseFields = setdiff(["Spectrum"; "Metrics"; "SignalIsClean"], ...
            string(fieldnames(noiseProfile)));
        missingDynamicsFields = setdiff("BandwidthHz", ...
            string(fieldnames(systemDynamics)));
        if ~any(string(fieldnames(systemDynamics)) == ...
                "BandwidthUpperConfidenceHz")
            missingDynamicsFields(end + 1) = ...
                "BandwidthUpperConfidenceHz";
        end
        if ~isempty(missingNoiseFields) || ~isempty(missingDynamicsFields)
            error("MeasurementFilter:InvalidInput", ...
                "Noise profile and system dynamics do not contain the required data.");
        end
        end

        function print_summary(~, result)
        fprintf("\n===================================================\n");
        fprintf("    MEASUREMENT FILTER DESIGN                       \n");
        fprintf("===================================================\n");
        fprintf("Selected strategy         : %s\n", result.FilterStrategy);
        fprintf("Selected filter           : %s\n", result.FilterType);
        fprintf("Implementation            : %s\n", result.ImplementationKind);
        fprintf("Fitted plant bandwidth    : %.4g Hz\n", ...
            result.FittedPlantBandwidthHz);
        fprintf("Bandwidth upper confidence: %.4g Hz\n", ...
            result.BandwidthUpperConfidenceHz);
        fprintf("Protected useful band     : %.4g to %.4g Hz\n", ...
            result.UsefulFrequencyBandHz(1), result.UsefulFrequencyBandHz(2));
        fprintf("Useful-band distortion    : %.3f dB, %.2f deg\n", ...
            result.WorstUsefulBandMagnitudeDb, ...
            result.WorstUsefulBandPhaseDegrees);
        fprintf("Noise RMS                 : %.4g -> %.4g\n", ...
            result.UnfilteredNoiseRms, result.PredictedFilteredNoiseRms);
        fprintf("Predicted noise ratio     : %.2f%% (need <= %.2f%%)\n", ...
            100 * result.PredictedNoiseRatio, ...
            100 * result.MaximumCleanNoiseRatio);
        fprintf("===================================================\n");
        end

        function plot_design(obj, result, noiseProfile, outputUnits)
        frequencyHz = noiseProfile.Spectrum.FrequencyHz(:);
        response = measurement_filtering.DigitalFilterMath.frequency_response( ...
            result.SecondOrderSections, frequencyHz, result.SampleRateHz);
        rawOutput = noiseProfile.MeasuredOutput(:);
        filteredOutput = measurement_filtering.DigitalFilterMath.apply_sections( ...
            result.SecondOrderSections, rawOutput);
        magnitudeDb = 20 * log10(max(abs(response), realmin));
        phaseDegrees = rad2deg(unwrap(angle(response)));

        figure("Name", "Measurement Filter Design", "NumberTitle", "off");
        layout = tiledlayout(3, 1, "TileSpacing", "compact");

        outputAxes = nexttile(layout);
        filteredLine = plot(outputAxes, noiseProfile.TimeSeconds, filteredOutput, ...
            "b", "LineWidth", 1.3);
        hold(outputAxes, "on");
        rawLine = plot(outputAxes, noiseProfile.TimeSeconds, rawOutput, "--", ...
            "Color", [0.70 0.70 0.70], "LineWidth", 1.5);
        xlabel(outputAxes, "Time (seconds)");
        ylabel(outputAxes, sprintf("Output (%s)", outputUnits));
        title(outputAxes, "Measured Output Before and After Filtering");
        legend(outputAxes, [rawLine, filteredLine], ...
            "Raw", "Filtered", "Location", "best");
        grid(outputAxes, "on");

        magnitudeAxes = nexttile(layout);
        plot(magnitudeAxes, frequencyHz, magnitudeDb, "LineWidth", 1.5);
        hold(magnitudeAxes, "on");
        yline(magnitudeAxes, -result.MaximumMagnitudeLossDb, "--k");
        obj.plot_frequency_boundaries(magnitudeAxes, result);
        ylabel(magnitudeAxes, "Magnitude (dB)");
        title(magnitudeAxes, "Filter Magnitude");
        grid(magnitudeAxes, "on");

        phaseAxes = nexttile(layout);
        plot(phaseAxes, frequencyHz, phaseDegrees, "LineWidth", 1.5);
        hold(phaseAxes, "on");
        yline(phaseAxes, result.MaximumPhaseDistortionDegrees, "--k");
        yline(phaseAxes, -result.MaximumPhaseDistortionDegrees, "--k");
        obj.plot_frequency_boundaries(phaseAxes, result);
        xlabel(phaseAxes, "Frequency (Hz)");
        ylabel(phaseAxes, "Phase (degrees)");
        title(phaseAxes, "Filter Phase");
        grid(phaseAxes, "on");

        linkaxes([magnitudeAxes, phaseAxes], "x");
        end

        function plot_frequency_boundaries(~, axesHandle, result)
        xline(axesHandle, result.FittedPlantBandwidthHz, ...
            "-", "Useful band");
        xline(axesHandle, result.UsefulFrequencyBandHz(2), ...
            "--", "Guard boundary");
        end
    end

    methods (Static, Access = private)
        function strategies = default_strategies()
        strategies = { ...
            measurement_filtering.strategies.BypassFilterStrategy(), ...
            measurement_filtering.strategies.LowPassFilterStrategy(), ...
            measurement_filtering.strategies.HighPassFilterStrategy(), ...
            measurement_filtering.strategies.FixedNotchFilterStrategy()};
        end
    end
end
