classdef (Abstract) MeasurementFilterStrategy
    methods (Abstract)
        candidates = generate(obj, context)
    end
end
