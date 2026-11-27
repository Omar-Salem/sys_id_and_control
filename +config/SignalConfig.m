classdef SignalConfig
    methods (Static)
        function indices = operational_output_indices(cfg)
        types = lower(strtrim(string({cfg.outputs.signalType})));
        assert(all(ismember(types,["direct","differentiated","diagnostic","disturbance","auxiliary"])), ...
            'SYSID:InvalidSignalType','Unknown configured output signal type.');
        indices = find(ismember(types,["direct","differentiated"]));
        if isempty(indices)
            error('SYSID:MissingOperationalOutput', ...
                'At least one filtered operational output must be configured.');
        end
        end

        function indices = model_output_indices(cfg)
        indices=find(ismember(lower(string({cfg.outputs.signalType})), ...
            ["direct","differentiated","auxiliary"]));
        end

        function indices = disturbance_indices(cfg)
        indices=find(lower(string({cfg.outputs.signalType}))=="disturbance");
        end

        function name = primary_input_name(cfg)
        name = config.SignalConfig.channel_text( ...
            cfg.actuators(1), ...
            "name", ...
            "u1");
        end

        function units = primary_input_units(cfg)
        units = config.SignalConfig.channel_text( ...
            cfg.actuators(1), ...
            "units", ...
            "");
        end

        function lowerLimit = primary_input_lower_limit(cfg)
        lowerLimit = cfg.actuators(1).lowerLimit;
        end

        function upperLimit = primary_input_upper_limit(cfg)
        upperLimit = cfg.actuators(1).upperLimit;
        end

        function dataType = primary_input_data_type(cfg)
        dataType = string(cfg.actuators(1).dataType);
        end

        function quantum = primary_input_quantum(cfg)
        dataType = signals.InputDataType.canonical_input_data_type( ...
            config.SignalConfig.primary_input_data_type(cfg));
        integerDataTypes = [ ...
            "int8", "uint8", ...
            "int16", "uint16", ...
            "int32", "uint32"];
        if any(dataType == integerDataTypes)
            quantum = 1;
            return
        end

        error("SYSID:UnknownActuatorResolution", ...
            "A physical command quantum is required for actuator data type '%s'.", ...
            dataType);
        end

        function name = primary_output_name(cfg)
        name = config.SignalConfig.channel_text( ...
            cfg.outputs(1), ...
            "name", ...
            "y1");
        end

        function units = primary_output_units(cfg)
        units = config.SignalConfig.channel_text( ...
            cfg.outputs(1), ...
            "units", ...
            "");
        end

        function names = input_names(cfg, channelCount)
        arguments
            cfg
            channelCount = []
        end

        names = config.SignalConfig.channel_names( ...
            cfg.actuators, ...
            "u", ...
            channelCount);
        end

        function names = output_names(cfg, channelCount)
        arguments
            cfg
            channelCount = []
        end

        names = config.SignalConfig.channel_names( ...
            cfg.outputs, ...
            "y", ...
            channelCount);
        end

        function units = input_units(cfg, channelCount)
        arguments
            cfg
            channelCount = []
        end

        units = config.SignalConfig.channel_units( ...
            cfg.actuators, ...
            channelCount);
        end

        function units = output_units(cfg, channelCount)
        arguments
            cfg
            channelCount = []
        end

        units = config.SignalConfig.channel_units( ...
            cfg.outputs, ...
            channelCount);
        end
    end

    methods (Static, Access = private)
        function tf = struct_has_member(value, fieldName)
        tf = isstruct(value) && any(strcmp(fieldnames(value), char(fieldName)));
        end

        function text = channel_text(channelCfg, fieldName, defaultText)
        text = string(defaultText);
        if ~config.SignalConfig.struct_has_member(channelCfg, fieldName)
            return
        end

        candidateText = strtrim(string(channelCfg.(char(fieldName))));
        if strlength(candidateText) > 0
            text = candidateText;
        end
        end

        function names = channel_names(channels, defaultPrefix, channelCount)
        count = config.SignalConfig.resolved_channel_count(channels, channelCount);
        channelNames = strings(1, count);

        for channelIndex = 1:count
            defaultName = defaultPrefix + string(channelIndex);
            if channelIndex <= numel(channels)
                channelNames(channelIndex) = config.SignalConfig.channel_text( ...
                    channels(channelIndex), ...
                    "name", ...
                    defaultName);
                continue
            end

            channelNames(channelIndex) = defaultName;
        end

        names = cellstr(channelNames);
        end

        function units = channel_units(channels, channelCount)
        count = config.SignalConfig.resolved_channel_count(channels, channelCount);
        channelUnits = strings(1, count);

        for channelIndex = 1:count
            sourceIndex = channelIndex;
            if channelIndex > numel(channels) && isscalar(channels)
                sourceIndex = 1;
            end

            if sourceIndex <= numel(channels)
                channelUnits(channelIndex) = config.SignalConfig.channel_text( ...
                    channels(sourceIndex), ...
                    "units", ...
                    "");
            end
        end

        units = cellstr(channelUnits);
        end

        function count = resolved_channel_count(channels, requestedCount)
        if isempty(requestedCount)
            count = numel(channels);
            return
        end

        if isnumeric(requestedCount) && isscalar(requestedCount) && ...
                isfinite(requestedCount) && requestedCount > 0 && ...
                requestedCount == round(requestedCount)
            count = double(requestedCount);
            return
        end

        error("SYSID:InvalidSignalChannelCount", ...
            "Signal channel count must be a positive integer.");
        end

    end
end
