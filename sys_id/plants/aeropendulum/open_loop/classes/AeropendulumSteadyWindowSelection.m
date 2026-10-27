classdef AeropendulumSteadyWindowSelection
    % Select the earliest stable suffix, never an isolated quiet window.
    methods (Static)
        function selection = run(windows, responseSpan, settings)
        selection = struct('Established', false, 'FirstWindow', NaN, ...
            'WindowCount', 0, 'Reason', "No consecutive resolved steady windows were established.", ...
            'Diagnostics', table());
        tolerance = settings.maximumDriftToResponseSpanRatio*responseSpan;
        for first = 1:height(windows)-settings.minimumConsecutiveWindows+1
            tail = windows(first:end, :);
            rmsLimit = settings.maximumRmsVariationFraction*max(mean(tail.RmsNoiseRadians), tolerance);
            bandLimit = max(tolerance, settings.maximumRmsVariationFraction*mean(tail.InBandRmsRadians));
            drift = max(tail.DriftSpanRadians);
            meanRange = range(tail.MeanPitchRadians);
            rmsRange = range(tail.RmsNoiseRadians);
            bandRange = range(tail.InBandRmsRadians);
            passed = [all(tail.SpectralBandResolved), drift <= tolerance, meanRange <= tolerance, ...
                rmsRange <= rmsLimit, bandRange <= bandLimit];
            labels = ["unresolved spectrum", "within-window drift", "between-window mean change", ...
                "total RMS variation", "in-band RMS variation"];
            failed = strjoin(labels(~passed), ", ");
            row = table(first, height(tail), tolerance, drift, meanRange, rmsLimit, rmsRange, ...
                bandLimit, bandRange, string(failed), ...
                'VariableNames', {'FirstWindow', 'WindowCount', 'DriftAndMeanLimit', ...
                'MaximumDrift', 'MeanRange', 'RmsVariationLimit', 'RmsRange', ...
                'InBandVariationLimit', 'InBandRange', 'FailedConditions'});
            selection.Diagnostics = [selection.Diagnostics; row];
            if all(passed)
                selection.Established = true;
                selection.FirstWindow = first;
                selection.WindowCount = height(tail);
                selection.Reason = "Consecutive final windows have stable mean, drift and RMS; earlier windows are transient diagnostics.";
                return
            end
            selection.Reason = "Final "+height(tail)+" windows fail: "+failed+".";
        end
        end
    end
end
