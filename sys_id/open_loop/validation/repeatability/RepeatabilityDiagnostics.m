classdef RepeatabilityDiagnostics
    % Descriptive run comparisons; never modifies the acceptance metrics.
    methods (Static)
        function diagnostics = run(result)
        y = result.OutputMatrix;
        count = size(y, 2);
        fs = result.Settings.SampleRateHz;
        maxLag = min(floor((size(y, 1)-3)/4), ...
            round(.25*fs/result.Settings.ExcitationFrequencyReferenceHz));
        maxLag = max(0, maxLag);
        indices = (maxLag+1:size(y, 1)-maxLag).';
        rows = cell(count, 1);
        for run = 1:count
            others = setdiff(1:count, run);
            reference = median(y(:, others), 2);
            deviation = y(:, run)-reference;
            [peak, peakIndex] = max(abs(deviation));
            raw = result.RawRuns{run};
            elapsed = signals.RunData.elapsed_time_seconds(raw.t);
            resetCount = numel(result.ResetInput);
            baseline = max(1, floor(resetCount/2)):resetCount;
            output = double(signals.RunData.primary_output(raw));
            baselineMean = mean(output(baseline));
            baselineSlope = NaN;
            if numel(baseline) >= 2
                fit = polyfit(elapsed(baseline)-elapsed(baseline(1)), output(baseline), 1);
                baselineSlope = fit(1);
            end
            actualInput = double(raw.u(:));
            expectedInput = double(result.AppliedInput(:));
            mismatch = nnz(actualInput ~= expectedInput);
            cadenceError = diff(elapsed)-1/fs;
            [lag, gain, offset, residual, unshifted, boundary] = ...
                RepeatabilityDiagnostics.fit_lag(reference, y(:, run), indices, maxLag);
            rows{run} = table(run, baselineMean, baselineSlope, y(1, run), ...
                mismatch, sqrt(mean(cadenceError.^2)), sqrt(mean(deviation.^2)), ...
                peak, result.TimeSeconds(peakIndex), ...
                y(result.Metrics.PeakDeviationIndex, run)-result.Metrics.EnsembleCenter(result.Metrics.PeakDeviationIndex), ...
                lag/fs, gain, offset, unshifted, residual, boundary, ...
                'VariableNames', {'Run', 'BaselineMean', 'BaselineSlopePerSecond', 'FirstActiveOutput', ...
                'CommandMismatchSamples', 'CadenceErrorRmsSeconds', 'DeviationRms', ...
                'PeakDeviation', 'PeakTimeSeconds', 'DeviationAtGlobalPeak', ...
                'DiagnosticLagSeconds', 'DiagnosticGain', 'DiagnosticOffset', ...
                'GainOffsetResidualRms', 'LagGainOffsetResidualRms', 'LagAtSearchBoundary'});
        end
        boundary = result.Settings.ResetDurationSeconds;
        startup = result.TimeSeconds < boundary;
        phaseMasks = {true(size(startup)), startup, ~startup};
        phaseNames = ["Full response"; "Startup"; "Running"];
        sampleCounts = zeros(numel(phaseNames),1);
        runP95 = nan(numel(phaseNames),count);
        noiseP95 = nan(numel(phaseNames),1);
        residuals = abs(y-result.Metrics.EnsembleCenter);
        for phase = 1:numel(phaseMasks)
            selected = phaseMasks{phase};
            sampleCounts(phase) = nnz(selected);
            if sampleCounts(phase) == 0
                continue
            end
            runP95(phase,:) = prctile(residuals(selected,:),95,1,Method="inclusive");
            noiseP95(phase) = prctile(result.Metrics.StandardDeviationProfile(selected),95,Method="inclusive");
        end
        runP95 = 100*runP95/result.Metrics.ResponseSpan;
        noiseP95 = 100*noiseP95/result.Metrics.ResponseSpan;
        phaseSummary = table(phaseNames,sampleCounts,noiseP95,max(runP95,[],2), ...
            'VariableNames',{'Phase','SampleCount','RepeatabilityNoisePercent','WorstRunP95Percent'});
        phaseRuns = table((1:count).',runP95(1,:).',runP95(2,:).',runP95(3,:).', ...
            'VariableNames',{'Run','FullResponseP95Percent','StartupP95Percent','RunningP95Percent'});
        diagnostics = struct('RunTable', vertcat(rows{:}), 'MaximumLagSeconds', maxLag/fs, ...
            'PhaseBoundarySeconds', boundary, 'PhaseSummary', phaseSummary, 'PhaseRunTable', phaseRuns, ...
            'Interpretation', "Each run is compared with the median of the OTHER runs. " + ...
            "Positive diagnostic lag means the run is delayed. Lag/gain/offset fits use a fixed common interior. " + ...
            "These are descriptive fits, not causal delay estimates or proof of sensor noise. " + ...
            "Phase reports use the full-response ensemble median and span. Startup ends at the fitted settling time; " + ...
            "running includes all later transients. Empty phases are reported with zero samples and NaN statistics. " + ...
            "Acceptance uses the original full, unaligned outputs.");
        end


    end

    methods (Static, Access = private)
        function [lag, gain, offset, residual, unshifted, boundary] = fit_lag(reference, output, indices, maxLag)
        lag = NaN; gain = NaN; offset = NaN; residual = NaN; unshifted = NaN; boundary = false;
        if isempty(indices) || any(~isfinite([reference; output])) || range(reference(indices)) <= eps
            return
        end
        best = Inf;
        % Test zero first so a numerical tie cannot invent a time shift.
        lags = [0, reshape([1:maxLag; -(1:maxLag)], 1, [])];
        for candidate = lags
            design = [ones(numel(indices), 1), reference(indices-candidate)];
            parameters = design\output(indices);
            error = sqrt(mean((output(indices)-design*parameters).^2));
            if candidate == 0
                unshifted = error;
            end
            if error < best-1e-12
                best = error;
                lag = candidate; offset = parameters(1); gain = parameters(2); residual = error;
            end
        end
        boundary = maxLag > 0 && abs(lag) == maxLag;
        end
    end
end
