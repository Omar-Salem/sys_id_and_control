classdef MeasurementFilterDesigner
    % Shared SOS candidate search with injected measurement assessment.
    properties (Access = private)
        Settings
        Requirements
        Policy
    end

    methods
        function obj = MeasurementFilterDesigner(settings, requirements, policy)
        arguments
            settings struct
            requirements struct
            policy measurement_filtering.MeasurementFilterDesignPolicy
        end
        obj.Settings = settings;
        obj.Requirements = requirements;
        obj.Policy = policy;
        end

        function result = run(obj)
        evidence = obj.Policy.prepare();
        noise = evidence.Assessment;
        result = struct('EvidenceDescription', evidence.Description, 'Status', "NotRequired", 'Reason', "Signal is already clean.", ...
            'Family', "", 'NotchCenterHz', NaN, 'NotchBandwidthHz', NaN, ...
            'AchievedCutoffHz', NaN, 'SecondOrderSections', single([]), 'Order', NaN, 'CutoffHz', NaN, ...
            'ProtectedBandUpperHz', NaN, 'GainErrorDb', NaN, 'PhaseLagDegrees', NaN, ...
            'RawAssessment', [], 'Assessment', [], ...
            'Candidates', table(), 'NoiseHeadroomFraction', NaN, ...
            'WorstRmsNoiseRatio', NaN, 'WorstInBandNoiseRatio', NaN, ...
            'RequiresFirmwareValidation', false);
        if noise.SignalIsClean
            result.Reason = "Signal is already clean. Evidence: "+evidence.Description+".";
            return
        end
        result.Status = "Rejected";
        result.Reason = "Filtering requires an established steady sequence, finite data, a usable response, a resolved spectrum and clean in-band measurements.";
        if ~measurement_filtering.MeasurementFilterDesigner.eligible(noise.Checks)
            return
        end

        rawOutput = evidence.RawOutput;
        if isempty(rawOutput) || any(~isfinite(rawOutput))
            result.Reason = "Finite unfiltered diagnostic measurements are required to design a replacement filter.";
            return
        end
        rawAssessment = obj.Policy.assess(rawOutput);
        result.RawAssessment = rawAssessment;
        if ~measurement_filtering.MeasurementFilterDesigner.eligible(rawAssessment.Checks)
            result.Reason = "Diagnostic measurements fail the response, resolution or in-band prerequisites for filter design.";
            return
        end

        settings = obj.validated_settings();
        fs = obj.Requirements.SampleRateHz;
        protectedBand = obj.Requirements.ProtectedBandUpperHz;
        result.ProtectedBandUpperHz = protectedBand;
        specifications = measurement_filtering.MeasurementFilterCandidates.build(settings, fs, protectedBand, rawAssessment.Spectrum);
        frequencyHz = linspace(0, protectedBand, 128).';
        rows = zeros(0, 12);
        bestUtilization = Inf;
        for specification = specifications
            order = specification.Order;
            cutoff = specification.CutoffHz;
            sos = specification.Sections;
            [gainError, phaseLag, stable] = measurement_filtering.MeasurementFilterDesigner.band_response(sos, frequencyHz, fs);
            dynamicsPreserved = stable && gainError <= settings.maximumPassbandLossDb && ...
                phaseLag <= settings.maximumPhaseLagDegrees;
            signalClean = false;
            rmsRatio = NaN;
            inBandRatio = NaN;
            utilization = Inf;
            windowsResolved = false;
            operationalUtilization = NaN;
            if dynamicsPreserved
                assessment = obj.Policy.assess(double(obj.Policy.replay(sos, rawOutput)));
                signalClean = assessment.SignalIsClean;
                [rmsRatio, inBandRatio, utilization, windowsResolved] = ...
                    obj.noise_budget(assessment);
                operationalUtilization = obj.Policy.operational_noise_utilization(assessment);
                if ~isnan(operationalUtilization)
                    utilization = max(utilization, operationalUtilization);
                end
            end
            accepted = dynamicsPreserved && signalClean && windowsResolved && ...
                utilization <= 1-settings.minimumNoiseHeadroomFraction;
            rows(end + 1, :) = [order, cutoff, gainError, phaseLag, signalClean, ...
                rmsRatio, inBandRatio, 1-utilization, windowsResolved, accepted, stable, operationalUtilization]; %#ok<AGROW>
            % Prefer the largest worst-window noise reserve; equal reserve
            % prefers less phase distortion, then the simpler filter.
            key = [utilization, phaseLag, order, -cutoff];
            bestKey = [bestUtilization, result.PhaseLagDegrees, result.Order, -result.CutoffHz];
            [~, ranking] = sortrows([key; bestKey]);
            if accepted && (isinf(bestUtilization) || ranking(1) == 1)
                bestUtilization = utilization;
                result.Status = "ReadyForDeployment";
                result.Reason = "All candidates evaluated; selected maximum worst-window noise headroom within gain/phase limits. Fresh firmware validation is required. Evidence: "+evidence.Description+".";
                result.SecondOrderSections = sos;
                result.Family = specification.Family;
                result.NotchCenterHz = specification.NotchCenterHz;
                result.NotchBandwidthHz = specification.NotchBandwidthHz;
                result.Order = order;
                result.CutoffHz = cutoff;
                result.AchievedCutoffHz = specification.AchievedCutoffHz;
                result.GainErrorDb = gainError;
                result.PhaseLagDegrees = phaseLag;
                result.NoiseHeadroomFraction = 1-utilization;
                result.WorstRmsNoiseRatio = rmsRatio;
                result.WorstInBandNoiseRatio = inBandRatio;
                result.Assessment = assessment;
                result.RequiresFirmwareValidation = true;
            end
        end
        result.Candidates = measurement_filtering.MeasurementFilterDesigner.candidate_table( ...
            rows, settings, obj.Requirements.NoiseLimits);
        result.Candidates.Family = string({specifications.Family}).';
        result.Candidates.AchievedCutoffHz = [specifications.AchievedCutoffHz].';
        result.Candidates.NotchCenterHz = [specifications.NotchCenterHz].';
        result.Candidates.NotchBandwidthHz = [specifications.NotchBandwidthHz].';
        if ~result.RequiresFirmwareValidation
            result.Reason = "No candidate met the gain/phase limits and required noise headroom across steady and supplied operational evidence.";
        end
        end
    end

    methods (Static)
        function output = apply_filter(sos, measurement)
        % MATLAB's causal DF2T filter, with the same constant-input reset as MCU code.
        output = single(measurement(:));
        if isempty(output)
            return
        end
        initialInput = output(1);
        for index = 1:size(sos, 1)
            b = single(sos(index, 1:3));
            a = single(sos(index, 4:6));
            gain = (b(1) + b(2) + b(3)) / (a(1) + a(2) + a(3));
            initialOutput = gain * initialInput;
            state = [initialOutput - b(1)*initialInput; ...
                b(3)*initialInput - a(3)*initialOutput];
            output = filter(b, a, output, state);
            initialInput = initialOutput;
        end
        end
    end

    methods (Access = private)
        function settings = validated_settings(obj)
        settings = obj.Settings;
        validateattributes(obj.Requirements.ProtectedBandUpperHz, {'numeric'}, {'scalar', 'finite', 'positive', '<', obj.Requirements.SampleRateHz/2});
        validateattributes(obj.Requirements.NoiseLimits.maximumRmsNoiseToResponseSpanRatio, {'numeric'}, {'scalar', 'finite', 'positive'});
        validateattributes(obj.Requirements.NoiseLimits.maximumInBandNoiseToResponseSpanRatio, {'numeric'}, {'scalar', 'finite', 'positive'});
        validateattributes(obj.Requirements.SampleRateHz, {'numeric'}, {'scalar', 'finite', 'positive'});
        validateattributes(settings.lowPassButterworthOrders, {'numeric'}, ...
            {'vector', 'nonempty', 'finite', 'integer', 'positive', 'even'});
        validateattributes(settings.lowPassMinimumCutoffToUsefulBandRatio, {'numeric'}, ...
            {'scalar', 'finite', '>=', 1});
        validateattributes(settings.maximumPassbandLossDb, {'numeric'}, {'scalar', 'finite', 'positive'});
        validateattributes(settings.maximumPhaseLagDegrees, {'numeric'}, {'scalar', 'finite', 'positive', '<', 180});
        validateattributes(settings.lowPassFirOrders, {'numeric'}, ...
            {'vector', 'nonempty', 'finite', 'integer', 'positive'});
        validateattributes(settings.notchMaximumPeakCount, {'numeric'}, {'scalar', 'integer', 'nonnegative', 'finite'});
        validateattributes(settings.notchMinimumPeakToMedianRatio, {'numeric'}, {'scalar', 'finite', '>', 1});
        validateattributes(settings.notchBandwidthToCenterRatios, {'numeric'}, {'vector', 'nonempty', 'finite', 'positive', '<', 1});
        validateattributes(settings.minimumNoiseHeadroomFraction, {'numeric'}, ...
            {'scalar', 'finite', '>=', 0, '<', 1});
        validateattributes(settings.cutoffCandidateCount, {'numeric'}, {'scalar', 'finite', 'integer', '>=', 2});
        end

        function [rmsRatio, inBandRatio, utilization, resolved] = noise_budget(obj, assessment)
        windows = assessment.WindowSummary;
        resolved = assessment.WindowsResolved;
        span = assessment.Metrics.ResponseSpan;
        rmsValues = [assessment.Metrics.RmsNoiseRatio; windows.RmsNoise/span];
        bandValues = [assessment.Metrics.InBandNoiseRatio; windows.InBandRmsNoise/span];
        rmsRatio = max(rmsValues);
        inBandRatio = max(bandValues);
        limits = obj.Requirements.NoiseLimits;
        utilization = max([rmsValues/limits.maximumRmsNoiseToResponseSpanRatio; ...
            bandValues/limits.maximumInBandNoiseToResponseSpanRatio]);
        if any(~isfinite([rmsValues; bandValues]))
            utilization = Inf;
        end
        end


    end

    methods (Static, Access = private)
        function value = eligible(checks)
        value = checks.SteadyStateEstablished && checks.OutputFinite && checks.ResponseSpanUsable && ...
            checks.SpectralBandResolved && checks.InBandNoiseClean;
        end

        function [gainError, phaseLag, stable] = band_response(sos, frequencyHz, sampleRateHz)
        response = ones(size(frequencyHz));
        stable = all(isfinite(sos), 'all');
        dcGain = single(1);
        for index = 1:size(sos, 1)
            b = double(sos(index, 1:3));
            a = double(sos(index, 4:6));
            stable = stable && all(abs(roots(a)) < 1);
            dcGain = dcGain * sum(sos(index, 1:3)) / sum(sos(index, 4:6));
            response = response .* freqz(b, a, frequencyHz, sampleRateHz);
        end
        stable = stable && abs(double(dcGain) - 1) <= 1e-4;
        gainError = max(abs(20*log10(abs(response))));
        phaseLag = max(abs(unwrap(angle(response)))) * 180/pi;
        end

        function candidates = candidate_table(rows, settings, noiseLimits)
        candidates = array2table(rows, 'VariableNames', ...
            {'Order', 'CutoffHz', 'GainErrorDb', 'PhaseLagDegrees', 'SignalClean', ...
            'WorstRmsNoiseRatio', 'WorstInBandNoiseRatio', 'NoiseHeadroomFraction', 'WindowsResolved', 'Accepted', 'StableAndUnityDc', 'OperationalNoiseUtilization'});
        candidates.GainMarginDb = settings.maximumPassbandLossDb-candidates.GainErrorDb;
        candidates.PhaseMarginDegrees = settings.maximumPhaseLagDegrees-candidates.PhaseLagDegrees;
        candidates.ReplayEvaluated = logical(candidates.StableAndUnityDc) & ...
            candidates.GainMarginDb >= 0 & candidates.PhaseMarginDegrees >= 0;
        candidates.NoiseHeadroomFraction(~candidates.ReplayEvaluated) = NaN;
        candidates.RmsHeadroomPercent = 100*(1-candidates.WorstRmsNoiseRatio/ ...
            noiseLimits.maximumRmsNoiseToResponseSpanRatio);
        candidates.InBandHeadroomPercent = 100*(1-candidates.WorstInBandNoiseRatio/ ...
            noiseLimits.maximumInBandNoiseToResponseSpanRatio);
        candidates.ReserveMarginPercentagePoints = ...
            100*(candidates.NoiseHeadroomFraction-settings.minimumNoiseHeadroomFraction);
        candidates.FailedConditions = strings(height(candidates), 1);
        labels = ["stability/unity DC gain", "gain error", "phase lag", ...
            "measurement cleanliness gate", "stable resolved window sequence", ...
            "total RMS reserve", "in-band RMS reserve", "replay not evaluated", "dynamic noise reserve"];
        for index = 1:height(candidates)
            replayed = candidates.ReplayEvaluated(index);
            passed = [logical(candidates.StableAndUnityDc(index)), ...
                candidates.GainMarginDb(index) >= 0, candidates.PhaseMarginDegrees(index) >= 0, ...
                ~replayed || candidates.SignalClean(index), ...
                ~replayed || candidates.WindowsResolved(index), ...
                ~replayed || candidates.RmsHeadroomPercent(index) >= 100*settings.minimumNoiseHeadroomFraction, ...
                ~replayed || candidates.InBandHeadroomPercent(index) >= 100*settings.minimumNoiseHeadroomFraction, ...
                replayed, ~replayed || isnan(candidates.OperationalNoiseUtilization(index)) || ...
                    candidates.OperationalNoiseUtilization(index) <= 1-settings.minimumNoiseHeadroomFraction];
            candidates.FailedConditions(index) = strjoin(labels(~passed), ", ");
        end
        end
    end
end
