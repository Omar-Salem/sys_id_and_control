classdef AeropendulumSteadyWindowSelection
    % Select the earliest stable suffix, never an isolated quiet window.
    methods (Static)
        function selection = run(windows, responseSpan, settings)
        selection = struct('Established', false, 'FirstWindow', NaN, ...
            'WindowCount', 0, 'Reason', "No consecutive resolved steady windows were established.");
        tolerance = settings.maximumDriftToResponseSpanRatio*responseSpan;
        for first = 1:height(windows)-settings.minimumConsecutiveWindows+1
            tail = windows(first:end, :);
            rmsScale = max(mean(tail.RmsNoiseRadians), tolerance);
            stable = all(tail.SpectralBandResolved) && ...
                all(tail.DriftSpanRadians <= tolerance) && ...
                range(tail.MeanPitchRadians) <= tolerance && ...
                range(tail.RmsNoiseRadians) <= settings.maximumRmsVariationFraction*rmsScale && ...
                range(tail.InBandRmsRadians) <= max(tolerance, ...
                    settings.maximumRmsVariationFraction*mean(tail.InBandRmsRadians));
            if stable
                selection.Established = true;
                selection.FirstWindow = first;
                selection.WindowCount = height(tail);
                selection.Reason = "Consecutive final windows have stable mean, drift and RMS; earlier windows are transient diagnostics.";
                return
            end
        end
        end
    end
end
