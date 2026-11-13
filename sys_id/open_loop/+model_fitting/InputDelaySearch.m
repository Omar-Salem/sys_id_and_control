classdef InputDelaySearch
    methods (Static)
        function samples = from_dynamics(dynamics, sampleTimeSeconds)
        validateattributes(sampleTimeSeconds, {'numeric'}, {'scalar','finite','positive'});
        lower = dynamics.InputDelayLowerConfidence;
        upper = dynamics.InputDelayUpperConfidence;
        validateattributes(lower, {'numeric'}, {'scalar','finite','nonnegative'});
        validateattributes(upper, {'numeric'}, {'scalar','finite','>=',lower});
        validateattributes(dynamics.InputDelay, {'numeric'}, {'scalar','finite','>=',lower,'<=',upper});
        % Bound the search by sample-delay bins intersecting the confidence interval.
        % Half a sample accounts for nearest-grid quantization, not extra fit uncertainty.
        lowerBin = lower/sampleTimeSeconds-.5;
        upperBin = upper/sampleTimeSeconds+.5;
        roundingTolerance = 16*eps(max([1,abs(lowerBin),abs(upperBin)]));
        first = max(0, ceil(lowerBin-roundingTolerance));
        last = max(first, floor(upperBin+roundingTolerance));
        % Search the estimate and adjacent samples, plus uncertainty endpoints.
        % This caps the expensive nonlinear search at five distinct delays.
        center = round(dynamics.InputDelay/sampleTimeSeconds);
        local = min(last,max(first,center+(-1:1)));
        samples = unique([first,local,last]);
        end

        function samples = refine(searched, preferred)
        searched = sort(unique(searched));
        samples = [];
        for center = unique(preferred)
            index = find(searched == center, 1);
            left = searched(max(1, index - 1));
            right = searched(min(numel(searched), index + 1));
            samples = [samples, center - 1, center + 1, ...
                floor((left + center) / 2), ceil((center + right) / 2)]; %#ok<AGROW>
        end
        samples = setdiff(samples(samples >= searched(1) & samples <= searched(end)), searched);
        end

        function atBoundary = report_boundary(selected, searched)
        bounds = [min(searched), max(searched)];
        atBoundary = ismember(selected, bounds);
        if ~atBoundary, return; end
        fprintf('Selected delay %d samples is at the searched confidence boundary [%d, %d].\n', ...
            selected, bounds(1), bounds(2));
        if bounds(1) < bounds(2) && selected > 0
            warning('ModelFit:DelaySearchBoundary', ...
                'Selected delay is at a confidence boundary; the best delay may lie outside the searched interval.');
        end
        end

    end
end
