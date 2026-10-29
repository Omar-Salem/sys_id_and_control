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

        function samples = candidates(delaySeconds, sampleTimeSeconds)
        arguments
            delaySeconds (1, 1) double {mustBeFinite, mustBeNonnegative}
            sampleTimeSeconds (1, 1) double {mustBeFinite, mustBePositive}
        end
        center = round(delaySeconds/sampleTimeSeconds);
        samples = unique([1:6, max(1, center+(-1:1))]);
        end
    end
end
