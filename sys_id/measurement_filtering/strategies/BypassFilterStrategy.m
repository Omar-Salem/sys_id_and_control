classdef BypassFilterStrategy < MeasurementFilterStrategy
    methods
        function candidates = generate(~, ~)
        candidates = MeasurementFilterCandidate.make( ...
            "bypass", "bypass", zeros(0, 5));
        end
    end
end
