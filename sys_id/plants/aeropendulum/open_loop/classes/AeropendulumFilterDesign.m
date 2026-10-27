classdef AeropendulumFilterDesign
    % Design against recorded raw pitch; acceptance still requires MCU validation.
    properties (Access = private)
        Config
        SystemDynamics
        NoiseProfile
    end

    methods
        function obj = AeropendulumFilterDesign(cfg, systemDynamics, noiseProfile)
        arguments
            cfg struct
            systemDynamics struct
            noiseProfile struct
        end
        obj.Config = cfg;
        obj.SystemDynamics = systemDynamics;
        baseline = AeropendulumNoiseProfileAnalysis.analyze_captures( ...
            cfg, systemDynamics, noiseProfile.RawRun, noiseProfile.Profile, noiseProfile.FreeCapture);
        noiseProfile.FreeCapture.SteadyIndices = baseline.SteadyIndices;
        noiseProfile.Checks.SteadyStateEstablished = baseline.SteadyState.Established;
        noiseProfile.SignalIsClean = noiseProfile.SignalIsClean && baseline.SteadyState.Established;
        obj.NoiseProfile = noiseProfile;
        end

        function result = run(obj)
        noise = obj.NoiseProfile;
        result = struct('Status', "NotRequired", 'Reason', "Signal is already clean.", ...
            'Family', "", 'NotchCenterHz', NaN, 'NotchBandwidthHz', NaN, ...
            'AchievedCutoffHz', NaN, 'SecondOrderSections', single([]), 'Order', NaN, 'CutoffHz', NaN, ...
            'ProtectedBandUpperHz', NaN, 'GainErrorDb', NaN, 'PhaseLagDegrees', NaN, ...
            'RawAssessment', [], 'Assessment', [], 'ClampedSummary', table(), ...
            'ClampedMeasured', ~isempty(noise.Clamped), ...
            'Candidates', table(), 'NoiseHeadroomFraction', NaN, ...
            'WorstRmsNoiseRatio', NaN, 'WorstInBandNoiseRatio', NaN, ...
            'RequiresFirmwareValidation', false);
        if noise.SignalIsClean
            if ~result.ClampedMeasured
                result.Reason = "Signal is clean over the recorded free-step range; clamped vibration was not measured.";
            end
            return
        end
        result.Status = "Rejected";
        result.Reason = "Filtering requires an established steady sequence, finite data, a usable response, a resolved spectrum and clean in-band measurements.";
        if isempty(noise.Free) || ~AeropendulumFilterDesign.eligible(noise.Checks)
            return
        end

        cfg = obj.Config;
        rawColumn = find(string({cfg.outputs.name}) == "rawPitchAngle", 1);
        stepRun = noise.FreeCapture.RawRun;
        clampedRun = noise.RawRun;
        if isempty(rawColumn) || size(stepRun.y, 2) < rawColumn || ...
                (~isempty(clampedRun.t) && size(clampedRun.y, 2) < rawColumn)
            result.Reason = "The raw-pitch diagnostic is required to design a replacement filter.";
            return
        end
        rawStep = double(stepRun.y(:, rawColumn));
        rawClamped = [];
        if result.ClampedMeasured
            rawClamped = double(clampedRun.y(:, rawColumn));
        end
        if any(~isfinite([rawStep; rawClamped]))
            result.Reason = "Raw-pitch diagnostics contain non-finite samples.";
            return
        end
        rawAssessment = obj.assess_replay(rawStep, rawClamped);
        result.RawAssessment = rawAssessment;
        if ~AeropendulumFilterDesign.eligible(rawAssessment.Checks)
            result.Reason = "Raw-pitch data fails the response, resolution or in-band prerequisites for low-pass design.";
            return
        end

        settings = obj.validated_settings();
        fs = cfg.mcu.sampleRateHz;
        % Match the audit's 3x identification ceiling, including bandwidth uncertainty.
        protectedBand = 3 * max([obj.SystemDynamics.BandwidthHz, ...
            obj.SystemDynamics.BandwidthUpperConfidenceHz]);
        result.ProtectedBandUpperHz = protectedBand;
        specifications = AeropendulumFilterCandidates.build(settings, fs, protectedBand, rawAssessment.Free.Spectrum);
        frequencyHz = linspace(0, protectedBand, 128).';
        rows = zeros(0, 12);
        bestUtilization = Inf;
        for specification = specifications
            order = specification.Order;
            cutoff = specification.CutoffHz;
            sos = specification.Sections;
            [gainError, phaseLag, stable] = AeropendulumFilterDesign.band_response(sos, frequencyHz, fs);
            dynamicsPreserved = stable && gainError <= settings.maximumPassbandLossDb && ...
                phaseLag <= settings.maximumPhaseLagDegrees;
            signalClean = false;
            clampedClean = NaN;
            rmsRatio = NaN;
            inBandRatio = NaN;
            utilization = Inf;
            windowsResolved = false;
            if dynamicsPreserved
                assessment = obj.assess_replay( ...
                    double(obj.apply_filter(sos, rawStep)), ...
                    double(obj.apply_filter(sos, rawClamped)));
                summary = obj.clamped_summary(rawAssessment, assessment);
                signalClean = assessment.SignalIsClean;
                if result.ClampedMeasured
                    clampedClean = all(summary.Passed);
                end
                [rmsRatio, inBandRatio, utilization, windowsResolved] = ...
                    obj.noise_budget(assessment);
            end
            accepted = dynamicsPreserved && signalClean && windowsResolved && ...
                utilization <= 1-settings.minimumNoiseHeadroomFraction && ...
                (~result.ClampedMeasured || clampedClean);
            rows(end + 1, :) = [order, cutoff, gainError, phaseLag, signalClean, ...
                clampedClean, rmsRatio, inBandRatio, 1-utilization, windowsResolved, accepted, stable]; %#ok<AGROW>
            % Prefer the largest worst-window noise reserve; equal reserve
            % prefers less phase distortion, then the simpler filter.
            key = [utilization, phaseLag, order, -cutoff];
            bestKey = [bestUtilization, result.PhaseLagDegrees, result.Order, -result.CutoffHz];
            [~, ranking] = sortrows([key; bestKey]);
            if accepted && (isinf(bestUtilization) || ranking(1) == 1)
                bestUtilization = utilization;
                result.Status = "ReadyForDeployment";
                result.Reason = "All candidates evaluated; selected maximum worst-window noise headroom within gain/phase limits. Fresh firmware validation is required.";
                if ~result.ClampedMeasured
                    result.Reason = result.Reason + " Evidence covers the recorded free-step range; clamped vibration was not measured.";
                end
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
                result.ClampedSummary = summary;
                result.RequiresFirmwareValidation = true;
            end
        end
        result.Candidates = AeropendulumFilterDesign.candidate_table( ...
            rows, settings, cfg.validation.noiseProfile, result.ClampedMeasured);
        result.Candidates.Family = string({specifications.Family}).';
        result.Candidates.AchievedCutoffHz = [specifications.AchievedCutoffHz].';
        result.Candidates.NotchCenterHz = [specifications.NotchCenterHz].';
        result.Candidates.NotchBandwidthHz = [specifications.NotchBandwidthHz].';
        if ~result.RequiresFirmwareValidation
            result.Reason = "No candidate met the gain/phase limits and required noise headroom across a consecutive stable window sequence and measured clamped holds.";
        end
        end
    end

    methods (Static)
        function output = apply_filter(sos, pitch)
        % MATLAB's causal DF2T filter, with the same constant-input reset as MCU code.
        output = single(pitch(:));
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
        settings = obj.Config.measurementFilter;
        validateattributes(obj.Config.mcu.sampleRateHz, {'numeric'}, {'scalar', 'finite', 'positive'});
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

        function assessment = assess_replay(obj, stepPitch, clampedPitch)
        dynamics = obj.SystemDynamics;
        freeCapture = obj.NoiseProfile.FreeCapture;
        freeCapture.RawRun.y(:, 1) = stepPitch;
        rawRun = obj.NoiseProfile.RawRun;
        if ~isempty(rawRun.t)
            rawRun.y(:, 1) = clampedPitch;
        end
        assessment = AeropendulumNoiseProfileAnalysis.analyze_captures( ...
            obj.Config, dynamics, rawRun, obj.NoiseProfile.Profile, freeCapture);
        end

        function [rmsRatio, inBandRatio, utilization, resolved] = noise_budget(obj, assessment)
        windows = assessment.FreeWindowSummary(assessment.FreeWindowSummary.UsedForSteadyNoise, :);
        resolved = assessment.SteadyState.Established && ...
            height(windows) >= obj.Config.validation.noiseProfile.steadyWindow.minimumConsecutiveWindows && ...
            all(windows.SpectralBandResolved);
        span = assessment.Metrics.ResponseSpan;
        rmsValues = [assessment.Metrics.RmsNoiseRatio; windows.RmsNoiseRadians/span];
        bandValues = [assessment.Metrics.InBandNoiseRatio; windows.InBandRmsRadians/span];
        if ~isempty(assessment.Clamped)
            rmsValues = [rmsValues; [assessment.Clamped.RmsNoise].'/span];
            bandValues = [bandValues; arrayfun(@(window) ...
                window.Spectrum.SegmentInBandRms, assessment.Clamped)/span];
        end
        rmsRatio = max(rmsValues);
        inBandRatio = max(bandValues);
        limits = obj.Config.validation.noiseProfile;
        utilization = max([rmsValues/limits.maximumRmsNoiseToResponseSpanRatio; ...
            bandValues/limits.maximumInBandNoiseToResponseSpanRatio]);
        if any(~isfinite([rmsValues; bandValues]))
            utilization = Inf;
        end
        end

        function summary = clamped_summary(obj, before, after)
        names = {'CommandUs', 'BeforeRmsRadians', 'AfterRmsRadians', ...
            'InBandRmsRadians', 'MeanPitchShiftRadians', 'Passed'};
        if isempty(after.Clamped)
            summary = table(zeros(0, 1), zeros(0, 1), zeros(0, 1), ...
                zeros(0, 1), zeros(0, 1), false(0, 1), 'VariableNames', names);
            return
        end
        limits = obj.Config.validation.noiseProfile;
        span = after.Metrics.ResponseSpan;
        rmsAfter = [after.Clamped.RmsNoise].';
        inBand = arrayfun(@(window) window.Spectrum.SegmentInBandRms, after.Clamped);
        resolved = arrayfun(@(window) window.Spectrum.SpectralBandResolved, after.Clamped);
        passed = resolved & isfinite(inBand) & ...
            rmsAfter <= limits.maximumRmsNoiseToResponseSpanRatio * span & ...
            inBand <= limits.maximumInBandNoiseToResponseSpanRatio * span;
        summary = table([after.Clamped.CommandUs].', [before.Clamped.RmsNoise].', ...
            rmsAfter, inBand, [after.Clamped.MeanPitchShiftRadians].', passed, ...
            'VariableNames', names);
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

        function candidates = candidate_table(rows, settings, noiseLimits, clampedMeasured)
        candidates = array2table(rows, 'VariableNames', ...
            {'Order', 'CutoffHz', 'GainErrorDb', 'PhaseLagDegrees', 'SignalClean', 'ClampedClean', ...
            'WorstRmsNoiseRatio', 'WorstInBandNoiseRatio', 'NoiseHeadroomFraction', 'WindowsResolved', 'Accepted', 'StableAndUnityDc'});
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
        for index = 1:height(candidates)
            failed = strings(0, 1);
            if ~candidates.StableAndUnityDc(index)
                failed(end+1) = "stability/unity DC gain";
            end
            if candidates.GainMarginDb(index) < 0
                failed(end+1) = "gain error";
            end
            if candidates.PhaseMarginDegrees(index) < 0
                failed(end+1) = "phase lag";
            end
            if candidates.ReplayEvaluated(index)
                if ~candidates.SignalClean(index)
                    failed(end+1) = "whole-capture noise gate";
                end
                if ~candidates.WindowsResolved(index)
                    failed(end+1) = "stable resolved window sequence";
                end
                if candidates.RmsHeadroomPercent(index) < 100*settings.minimumNoiseHeadroomFraction
                    failed(end+1) = "total RMS reserve";
                end
                if candidates.InBandHeadroomPercent(index) < 100*settings.minimumNoiseHeadroomFraction
                    failed(end+1) = "in-band RMS reserve";
                end
                if clampedMeasured && ~candidates.ClampedClean(index)
                    failed(end+1) = "clamped-hold noise gate";
                end
            else
                failed(end+1) = "replay not evaluated";
            end
            candidates.FailedConditions(index) = strjoin(failed, ", ");
        end
        end
    end
end
