classdef (Abstract) MeasurementFilterCodeWriter
    methods (Abstract)
        supported = supports(obj, filterDesign)
        write(obj, outputPath, filterDesign)
    end
end
