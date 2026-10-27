classdef InputDelaySearch
    methods (Static)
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
