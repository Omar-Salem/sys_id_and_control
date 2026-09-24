classdef SignalConfig
    methods (Static)
        function channels = actuator_channels(cfg)
        channels = config.SignalConfig.required_channels(cfg, "actuators");
        end

        function channels = output_channels(cfg)
        channels = config.SignalConfig.required_channels(cfg, "outputs");
        end

        function channel = primary_actuator(cfg)
        channels = config.SignalConfig.actuator_channels(cfg);
        channel = channels(1);
        end

        function channel = primary_output(cfg)
        channels = config.SignalConfig.output_channels(cfg);
        channel = channels(1);
        end

        function name = primary_input_name(cfg)
        name = config.SignalConfig.channel_text( ...
            config.SignalConfig.primary_actuator(cfg), ...
            "name", ...
            "u1");
        end

        function units = primary_input_units(cfg)
        units = config.SignalConfig.channel_text( ...
            config.SignalConfig.primary_actuator(cfg), ...
            "units", ...
            "");
        end

        function lowerLimit = primary_input_lower_limit(cfg)
        actuatorCfg = config.SignalConfig.primary_actuator(cfg);
        lowerLimit = actuatorCfg.lowerLimit;
        end

        function upperLimit = primary_input_upper_limit(cfg)
        actuatorCfg = config.SignalConfig.primary_actuator(cfg);
        upperLimit = actuatorCfg.upperLimit;
        end

        function dataType = primary_input_data_type(cfg)
        actuatorCfg = config.SignalConfig.primary_actuator(cfg);
        dataType = string(actuatorCfg.dataType);
        end

        function name = primary_output_name(cfg)
        name = config.SignalConfig.channel_text( ...
            config.SignalConfig.primary_output(cfg), ...
            "name", ...
            "y1");
        end

        function units = primary_output_units(cfg)
        units = config.SignalConfig.channel_text( ...
            config.SignalConfig.primary_output(cfg), ...
            "units", ...
            "");
        end

        function signalType = primary_output_signal_type(cfg)
        signalType = config.SignalConfig.channel_text( ...
            config.SignalConfig.primary_output(cfg), ...
            "signalType", ...
            "");
        end

        function names = input_names(cfg, channelCount)
        arguments
            cfg
            channelCount = []
        end

        names = config.SignalConfig.channel_names( ...
            config.SignalConfig.actuator_channels(cfg), ...
            "u", ...
            channelCount);
        end

        function names = output_names(cfg, channelCount)
        arguments
            cfg
            channelCount = []
        end

        names = config.SignalConfig.channel_names( ...
            config.SignalConfig.output_channels(cfg), ...
            "y", ...
            channelCount);
        end

        function units = input_units(cfg, channelCount)
        arguments
            cfg
            channelCount = []
        end

        units = config.SignalConfig.channel_units( ...
            config.SignalConfig.actuator_channels(cfg), ...
            channelCount);
        end

        function units = output_units(cfg, channelCount)
        arguments
            cfg
            channelCount = []
        end

        units = config.SignalConfig.channel_units( ...
            config.SignalConfig.output_channels(cfg), ...
            channelCount);
        end
    end

    methods (Static, Access = private)
        function channels = required_channels(cfg, fieldName)
        if config.SignalConfig.struct_has_member(cfg, fieldName)
            channels = cfg.(char(fieldName));
            if isstruct(channels) && ~isempty(channels)
                return
            end
        end

        error("SYSID:MissingSignalConfig", ...
            "Config must define a nonempty %s array.", ...
            fieldName);
        end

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
