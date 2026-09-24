classdef ConfigMerger
    methods (Static)
        function mergedConfig = merge(baseConfig, overlayConfig)
        mergedConfig = baseConfig;
        overlayFieldNames = fieldnames(overlayConfig);
        for fieldIndex = 1:numel(overlayFieldNames)
            fieldName = overlayFieldNames{fieldIndex};
            overlayValue = overlayConfig.(fieldName);
            if config.ConfigMerger.can_merge_struct_values( ...
                    mergedConfig, fieldName, overlayValue)
                mergedConfig.(fieldName) = config.ConfigMerger.merge_struct_values( ...
                    mergedConfig.(fieldName), overlayValue);
                continue
            end
            mergedConfig.(fieldName) = overlayValue;
        end
        end
    end

    methods (Static, Access = private)
        function tf = can_merge_struct_values(mergedConfig, fieldName, overlayValue)
        if ~config.ConfigMerger.struct_has_member(mergedConfig, fieldName)
            tf = false;
            return
        end
        baseValue = mergedConfig.(fieldName);
        tf = isstruct(baseValue) && isstruct(overlayValue) && ...
            isequal(size(baseValue), size(overlayValue));
        end

        function mergedValue = merge_struct_values(baseValue, overlayValue)
        if isscalar(baseValue)
            mergedValue = config.ConfigMerger.merge(baseValue, overlayValue);
            return
        end
        mergedValue = baseValue;
        for valueIndex = 1:numel(baseValue)
            mergedValue(valueIndex) = config.ConfigMerger.merge( ...
                baseValue(valueIndex), overlayValue(valueIndex));
        end
        end

        function tf = struct_has_member(value, fieldName)
        tf = isstruct(value) && any(strcmp(fieldnames(value), char(fieldName)));
        end
    end
end
