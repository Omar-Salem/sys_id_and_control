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
        obj.NoiseProfile = noiseProfile;
        end

        function result = run(obj)
        noise = obj.NoiseProfile;
        result = struct('Status', "NotRequired", 'Reason', "Signal is already clean.", ...
            'SecondOrderSections', single([]), 'Order', NaN, 'CutoffHz', NaN, ...
            'ProtectedBandUpperHz', NaN, 'GainErrorDb', NaN, 'PhaseLagDegrees', NaN, ...
            'RawAssessment', [], 'Assessment', [], 'ClampedSummary', table(), ...
            'ClampedMeasured', ~isempty(noise.Clamped), ...
            'Candidates', table(), 'RequiresFirmwareValidation', false);
        if noise.SignalIsClean
            if ~result.ClampedMeasured
                result.Reason = "Signal is clean over the recorded free-step range; clamped vibration was not measured.";
            end
            return
        end
        result.Status = "Rejected";
        result.Reason = "Filtering requires finite data, a usable response, a resolved spectrum and clean in-band measurements.";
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
        minimumCutoff = settings.lowPassMinimumCutoffToUsefulBandRatio * protectedBand;
        maximumCutoff = .45 * fs;
        if minimumCutoff >= maximumCutoff
            result.Reason = "The sample rate leaves no cutoff search range above the protected useful band.";
            return
        end
        cutoffs = logspace(log10(maximumCutoff), log10(minimumCutoff), settings.cutoffCandidateCount);
        frequencyHz = linspace(0, protectedBand, 128).';
        rows = zeros(0, 7);
        for order = sort(unique(settings.lowPassButterworthOrders(:))).'
            for cutoff = cutoffs
                sos = AeropendulumFilterDesign.design_sections(order, cutoff, fs);
                [gainError, phaseLag, stable] = AeropendulumFilterDesign.band_response(sos, frequencyHz, fs);
                dynamicsPreserved = stable && gainError <= settings.maximumPassbandLossDb && ...
                    phaseLag <= settings.maximumPhaseLagDegrees;
                signalClean = false;
                clampedClean = NaN;
                if dynamicsPreserved
                    assessment = obj.assess_replay( ...
                        double(obj.apply_filter(sos, rawStep)), ...
                        double(obj.apply_filter(sos, rawClamped)));
                    summary = obj.clamped_summary(rawAssessment, assessment);
                    signalClean = assessment.SignalIsClean;
                    if result.ClampedMeasured
                        clampedClean = all(summary.Passed);
                    end
                end
                accepted = dynamicsPreserved && signalClean && ...
                    (~result.ClampedMeasured || clampedClean);
                rows(end + 1, :) = [order, cutoff, gainError, phaseLag, signalClean, clampedClean, accepted]; %#ok<AGROW>
                if accepted
                    result.Status = "ReadyForDeployment";
                    result.Reason = "Causal replay passed; deploy and validate fresh firmware captures before Repeatability.";
                    if ~result.ClampedMeasured
                        result.Reason = "Causal replay passed over the recorded free-step range; clamped vibration was not measured. Deploy and validate fresh firmware captures before Repeatability.";
                    end
                    result.SecondOrderSections = sos;
                    result.Order = order;
                    result.CutoffHz = cutoff;
                    result.GainErrorDb = gainError;
                    result.PhaseLagDegrees = phaseLag;
                    result.Assessment = assessment;
                    result.ClampedSummary = summary;
                    result.Candidates = AeropendulumFilterDesign.candidate_table(rows);
                    result.RequiresFirmwareValidation = true;
                    return
                end
            end
        end
        result.Candidates = AeropendulumFilterDesign.candidate_table(rows);
        result.Reason = "No configured Butterworth candidate met the noise, gain and phase limits.";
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
        value = checks.OutputFinite && checks.ResponseSpanUsable && ...
            checks.SpectralBandResolved && checks.InBandNoiseClean;
        end

        function sos = design_sections(order, cutoffHz, sampleRateHz)
        [z, p, gain] = butter(order, cutoffHz / (sampleRateHz/2));
        sos = single(zp2sos(z, p, gain));
        % Normalize each section to unity DC gain to limit intermediate amplitudes.
        for index = 1:size(sos, 1)
            sos(index, 1:3) = sos(index, 1:3) * ...
                (sum(sos(index, 4:6)) / sum(sos(index, 1:3)));
        end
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

        function candidates = candidate_table(rows)
        candidates = array2table(rows, 'VariableNames', ...
            {'Order', 'CutoffHz', 'GainErrorDb', 'PhaseLagDegrees', 'SignalClean', 'ClampedClean', 'Accepted'});
        end
    end
end
