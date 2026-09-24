classdef BypassFilterStrategy < measurement_filtering.strategies.MeasurementFilterStrategy
    methods
        function candidates = generate(~, ~)
        candidates = measurement_filtering.MeasurementFilterCandidate.make( ...
            "bypass", "bypass", zeros(0, 5));
        end
    end
end
