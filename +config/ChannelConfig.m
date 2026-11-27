classdef ChannelConfig
    methods (Static)
        function cfg = normalize(cfg)
        if config.ChannelConfig.struct_has_member(cfg, "actuator") || ...
                config.ChannelConfig.struct_has_member(cfg, "output")
            error("SYSID:LegacyChannelConfig", ...
                "Plant config must use actuators and outputs arrays; actuator/output are not supported.");
        end
        cfg.actuators = config.ChannelConfig.normalize_array(cfg, "actuators");
        cfg.outputs = config.ChannelConfig.normalize_array(cfg, "outputs");
        for index=1:numel(cfg.outputs)
            cfg.outputs(index).signalType=config.OutputSignalType.from_config_value(cfg.outputs(index).signalType);
            cfg.outputs(index).signalRole=config.OutputSignalRole.from_config_value(cfg.outputs(index).signalRole);
        end
        end
    end

    methods (Static, Access = private)
        function channels = normalize_array(cfg, fieldName)
        if ~config.ChannelConfig.struct_has_member(cfg, fieldName)
            error("SYSID:MissingChannelConfig", ...
                "Plant config must define %s.", fieldName);
        end

        channels = cfg.(char(fieldName));
        if isempty(channels) && string(fieldName) == "outputs"
            channels = struct([]);
            return
        end
        if isstruct(channels) && ~isempty(channels)
            channels = channels(:);
            return
        end
        if iscell(channels)
            channels = config.ChannelConfig.cell_array_to_struct_array( ...
                channels, fieldName);
            return
        end
        error("SYSID:InvalidChannelConfig", ...
            "Plant config %s must be a nonempty array of objects.", fieldName);
        end

        function channels = cell_array_to_struct_array(channelCells, fieldName)
        channelCells = channelCells(:);
        if isempty(channelCells)
            error("SYSID:InvalidChannelConfig", ...
                "Plant config %s must be a nonempty array of objects.", fieldName);
        end

        allFieldNames = strings(0, 1);
        for channelIndex = 1:numel(channelCells)
            channel = channelCells{channelIndex};
            if isstruct(channel) && isscalar(channel)
                allFieldNames = unique( ...
                    [allFieldNames; string(fieldnames(channel))], "stable");
                continue
            end
            error("SYSID:InvalidChannelConfig", ...
                "Plant config %s channel %.0f must be an object.", ...
                fieldName, channelIndex);
        end

        channelTemplate = config.ChannelConfig.empty_channel_template(allFieldNames);
        channels = repmat(channelTemplate, numel(channelCells), 1);
        for channelIndex = 1:numel(channelCells)
            channel = channelCells{channelIndex};
            channelFieldNames = fieldnames(channel);
            for fieldIndex = 1:numel(channelFieldNames)
                channelFieldName = channelFieldNames{fieldIndex};
                channels(channelIndex).(channelFieldName) = ...
                    channel.(channelFieldName);
            end
        end
        end

        function channelTemplate = empty_channel_template(channelFieldNames)
        channelTemplate = struct();
        for fieldIndex = 1:numel(channelFieldNames)
            fieldName = char(channelFieldNames(fieldIndex));
            channelTemplate.(fieldName) = [];
        end
        end

        function tf = struct_has_member(value, fieldName)
        tf = isstruct(value) && any(strcmp(fieldnames(value), char(fieldName)));
        end
    end
end
