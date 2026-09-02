classdef ProjectConfig
    methods (Static)
        function cfg = build_cfg(configPath)
        arguments
            configPath
        end

        configPath = core.ProjectConfig.canonical_config_path(configPath);
        cfg = core.ProjectConfig.load_project_config(configPath);
        cfg = core.ProjectConfig.validate_channel_config_members(cfg);
        cfg = core.ProjectConfig.resolve_actuator_operating_limits(cfg);
        cfg = core.ProjectConfig.resolve_config_relative_paths(cfg, configPath);
        cfg = core.ProjectConfig.normalize_numeric_values(cfg);
        end
    end

    methods (Static, Access = private)
        function projectConfig = load_project_config(configPath)
        configPath = string(configPath);
        projectConfig = core.ProjectConfig.load_project_config_with_stack( ...
            configPath, ...
            strings(0, 1));
        end

        function projectConfig = load_project_config_with_stack( ...
                configPath, configStack)
        configPath = core.ProjectConfig.canonical_config_path(configPath);

        if ~isfile(configPath)
            error("SYSID:MissingConfigFile", ...
                "SysID config file not found: %s.", ...
                configPath);
        end

        if any(configStack == configPath)
            error("SYSID:RecursiveConfigExtends", ...
                "SysID config extends cycle includes: %s.", ...
                configPath);
        end

        rawConfig = jsondecode(fileread(configPath));
        if ~core.ProjectConfig.struct_has_member(rawConfig, "extends")
            projectConfig = rawConfig;
            return
        end

        baseConfigPath = core.ProjectConfig.resolve_extends_path( ...
            configPath, ...
            rawConfig.extends);
        overlayConfig = rmfield(rawConfig, "extends");
        baseConfig = core.ProjectConfig.load_project_config_with_stack( ...
            baseConfigPath, ...
            [configStack; configPath]);
        projectConfig = core.ProjectConfig.merge_config_structs( ...
            baseConfig, ...
            overlayConfig);
        end

        function configPath = canonical_config_path(configPath)
        configPath = string(configPath);
        if ~core.ProjectConfig.is_absolute_path(configPath)
            configPath = string(fullfile(pwd, char(configPath)));
        end

        configPath = core.ProjectConfig.normalize_path_segments(configPath);
        end

        function normalizedPath = normalize_path_segments(pathValue)
        pathSeparator = string(filesep);
        pathText = string(pathValue);
        if ispc
            pathText = replace(pathText, "/", pathSeparator);
        else
            pathText = replace(pathText, "\", pathSeparator);
        end

        segments = split(pathText, pathSeparator);
        normalizedSegments = strings(numel(segments), 1);
        normalizedSegmentCount = 0;
        for segmentIndex = 1:numel(segments)
            segment = segments(segmentIndex);
            if strlength(segment) == 0 || segment == "."
                continue
            end

            if segment == ".."
                if normalizedSegmentCount > 0
                    normalizedSegmentCount = normalizedSegmentCount - 1;
                end
                continue
            end

            normalizedSegmentCount = normalizedSegmentCount + 1;
            normalizedSegments(normalizedSegmentCount) = segment;
        end

        if normalizedSegmentCount == 0
            if startsWith(pathText, pathSeparator)
                normalizedPath = pathSeparator;
                return
            end

            normalizedPath = ".";
            return
        end

        normalizedSegments = normalizedSegments(1:normalizedSegmentCount);
        joinedPath = strjoin(normalizedSegments, pathSeparator);
        if startsWith(pathText, pathSeparator)
            normalizedPath = pathSeparator + joinedPath;
            return
        end

        normalizedPath = joinedPath;
        end

        function extendsPath = resolve_extends_path(configPath, rawExtendsPath)
        extendsPath = strtrim(string(rawExtendsPath));
        if strlength(extendsPath) == 0
            error("SYSID:InvalidConfigExtends", ...
                "SysID config extends path must be nonempty.");
        end

        if ~core.ProjectConfig.is_absolute_path(extendsPath)
            configFolder = fileparts(char(configPath));
            extendsPath = string(fullfile(configFolder, char(extendsPath)));
        end

        extendsPath = core.ProjectConfig.canonical_config_path(extendsPath);
        end

        function mergedConfig = merge_config_structs(baseConfig, overlayConfig)
        mergedConfig = baseConfig;
        overlayFieldNames = fieldnames(overlayConfig);

        for fieldIndex = 1:numel(overlayFieldNames)
            fieldName = overlayFieldNames{fieldIndex};
            overlayValue = overlayConfig.(fieldName);

            if core.ProjectConfig.can_merge_struct_values( ...
                    mergedConfig, ...
                    fieldName, ...
                    overlayValue)
                mergedConfig.(fieldName) = ...
                    core.ProjectConfig.merge_struct_values( ...
                    mergedConfig.(fieldName), ...
                    overlayValue);
                continue
            end

            mergedConfig.(fieldName) = overlayValue;
        end
        end

        function tf = can_merge_struct_values(mergedConfig, fieldName, overlayValue)
        if ~core.ProjectConfig.struct_has_member(mergedConfig, fieldName)
            tf = false;
            return
        end

        baseValue = mergedConfig.(fieldName);
        tf = isstruct(baseValue) && ...
            isstruct(overlayValue) && ...
            isequal(size(baseValue), size(overlayValue));
        end

        function mergedValue = merge_struct_values(baseValue, overlayValue)
        if isscalar(baseValue)
            mergedValue = core.ProjectConfig.merge_config_structs( ...
                baseValue, ...
                overlayValue);
            return
        end

        mergedValue = baseValue;
        for valueIndex = 1:numel(baseValue)
            mergedValue(valueIndex) = core.ProjectConfig.merge_config_structs( ...
                baseValue(valueIndex), ...
                overlayValue(valueIndex));
        end
        end

        function cfg = validate_channel_config_members(cfg)
        if core.ProjectConfig.struct_has_member(cfg, "actuator") || ...
                core.ProjectConfig.struct_has_member(cfg, "output")
            error("SYSID:LegacyChannelConfig", ...
                "Plant config must use actuators and outputs arrays; actuator/output are not supported.");
        end

        cfg.actuators = core.ProjectConfig.normalize_channel_array( ...
            cfg, ...
            "actuators");
        cfg.outputs = core.ProjectConfig.normalize_channel_array( ...
            cfg, ...
            "outputs");
        end

        function channels = normalize_channel_array(cfg, fieldName)
        if ~core.ProjectConfig.struct_has_member(cfg, fieldName)
            error("SYSID:MissingChannelConfig", ...
                "Plant config must define %s.", ...
                fieldName);
        end

        channels = cfg.(char(fieldName));
        if isstruct(channels) && ~isempty(channels)
            channels = channels(:);
            return
        end

        if iscell(channels)
            channels = core.ProjectConfig.cell_channel_array_to_struct_array( ...
                channels, ...
                fieldName);
            return
        end

        error("SYSID:InvalidChannelConfig", ...
            "Plant config %s must be a nonempty array of objects.", ...
            fieldName);
        end

        function channels = cell_channel_array_to_struct_array( ...
                channelCells, fieldName)
        channelCells = channelCells(:);
        if isempty(channelCells)
            error("SYSID:InvalidChannelConfig", ...
                "Plant config %s must be a nonempty array of objects.", ...
                fieldName);
        end

        channelFieldNames = strings(0, 1);
        for channelIndex = 1:numel(channelCells)
            channel = channelCells{channelIndex};
            if isstruct(channel) && isscalar(channel)
                channelFieldNames = unique( ...
                    [channelFieldNames; string(fieldnames(channel))], ...
                    "stable");
                continue
            end

            error("SYSID:InvalidChannelConfig", ...
                "Plant config %s channel %.0f must be an object.", ...
                fieldName, ...
                channelIndex);
        end

        channelTemplate = core.ProjectConfig.empty_channel_template( ...
            channelFieldNames);
        channels = repmat(channelTemplate, numel(channelCells), 1);
        for channelIndex = 1:numel(channelCells)
            channel = channelCells{channelIndex};
            channelFieldNames = fieldnames(channel);
            for fieldIndex = 1:numel(channelFieldNames)
                fieldName = channelFieldNames{fieldIndex};
                channels(channelIndex).(fieldName) = channel.(fieldName);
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

        function cfg = resolve_actuator_operating_limits(cfg)
        actuatorCfg = cfg.actuators;
        resolvedActuatorCfg = ...
            core.ProjectConfig.resolve_single_actuator_operating_limits( ...
            actuatorCfg(1));
        for actuatorIndex = 2:numel(actuatorCfg)
            resolvedActuatorCfg(actuatorIndex) = ...
                core.ProjectConfig.resolve_single_actuator_operating_limits( ...
                actuatorCfg(actuatorIndex));
        end

        cfg.actuators = resolvedActuatorCfg;
        end

        function actuatorCfg = resolve_single_actuator_operating_limits( ...
                actuatorCfg)
        hasOperatingLimitPercent = ...
            core.ProjectConfig.struct_has_member( ...
            actuatorCfg, ...
            "operatingLimitPercent");
        hasLowerLimit = core.ProjectConfig.struct_has_member( ...
            actuatorCfg, ...
            "lowerLimit");
        hasUpperLimit = core.ProjectConfig.struct_has_member( ...
            actuatorCfg, ...
            "upperLimit");

        if hasOperatingLimitPercent && (hasLowerLimit || hasUpperLimit)
            error("SYSID:AmbiguousActuatorLimits", ...
                "Use actuator.operatingLimitPercent or explicit actuator limits, not both.");
        end

        core.ProjectConfig.validate_full_scale_operating_span(actuatorCfg);

        if ~hasOperatingLimitPercent
            if hasLowerLimit || hasUpperLimit
                core.ProjectConfig.validate_explicit_actuator_limits( ...
                    actuatorCfg, ...
                    hasLowerLimit, ...
                    hasUpperLimit);
                return
            end

            actuatorCfg.lowerLimit = actuatorCfg.fullScaleLowerLimit;
            actuatorCfg.upperLimit = actuatorCfg.fullScaleUpperLimit;
            return
        end

        operatingScale = core.ProjectConfig.validated_operating_scale(actuatorCfg);
        [lowerLimit, upperLimit] = core.ProjectConfig.calculate_operating_limits( ...
            actuatorCfg.fullScaleLowerLimit, ...
            actuatorCfg.fullScaleUpperLimit, ...
            operatingScale);
        actuatorCfg.lowerLimit = core.ProjectConfig.round_integer_limit_if_needed( ...
            lowerLimit, ...
            actuatorCfg.dataType);
        actuatorCfg.upperLimit = core.ProjectConfig.round_integer_limit_if_needed( ...
            upperLimit, ...
            actuatorCfg.dataType);
        end

        function cfg = resolve_config_relative_paths(cfg, configPath)
        projectMembers = [
            "closedLoopMCUProject"
            "openLoopMCUProject"
        ];

        for memberIndex = 1:numel(projectMembers)
            cfg = core.ProjectConfig.resolve_config_relative_project_path( ...
                cfg, ...
                configPath, ...
                projectMembers(memberIndex));
        end
        end

        function cfg = resolve_config_relative_project_path( ...
                cfg, configPath, projectMember)
        if ~core.ProjectConfig.struct_has_member(cfg, projectMember)
            return
        end

        projectConfig = cfg.(char(projectMember));
        if ~core.ProjectConfig.struct_has_member(projectConfig, "path")
            return
        end

        projectPath = strtrim(string(projectConfig.path));
        if strlength(projectPath) == 0 || ...
                core.ProjectConfig.is_absolute_path(projectPath)
            return
        end

        configFolder = fileparts(char(configPath));
        cfg.(char(projectMember)).path = char( ...
            core.ProjectConfig.normalize_path_segments( ...
            fullfile(configFolder, char(projectPath))));
        end

        function tf = struct_has_member(value, fieldName)
        tf = isstruct(value) && any(strcmp(fieldnames(value), char(fieldName)));
        end

        function validate_full_scale_operating_span(actuatorCfg)
        requiredFields = [
            "fullScaleLowerLimit"
            "fullScaleUpperLimit"
        ];

        for fieldIndex = 1:numel(requiredFields)
            if ~core.ProjectConfig.struct_has_member(actuatorCfg, requiredFields(fieldIndex))
                error("SYSID:MissingActuatorFullScaleLimit", ...
                    "actuators[].%s is required to derive actuator input limits.", ...
                    requiredFields(fieldIndex));
            end
        end

        fullScaleLowerLimit = actuatorCfg.fullScaleLowerLimit;
        fullScaleUpperLimit = actuatorCfg.fullScaleUpperLimit;
        if fullScaleUpperLimit <= fullScaleLowerLimit
            error("SYSID:UnsupportedActuatorOperatingLimitPercent", ...
                "actuators[].fullScaleUpperLimit must be greater than fullScaleLowerLimit.");
        end
        end

        function validate_explicit_actuator_limits( ...
                actuatorCfg, hasLowerLimit, hasUpperLimit)
        if ~(hasLowerLimit && hasUpperLimit)
            error("SYSID:IncompleteActuatorLimits", ...
                "Use both actuators[].lowerLimit and actuators[].upperLimit, or neither.");
        end

        if actuatorCfg.upperLimit < actuatorCfg.lowerLimit
            error("SYSID:InvalidActuatorLimits", ...
                "actuators[].upperLimit must be greater than or equal to actuators[].lowerLimit.");
        end

        if actuatorCfg.lowerLimit < actuatorCfg.fullScaleLowerLimit || ...
                actuatorCfg.upperLimit > actuatorCfg.fullScaleUpperLimit
            error("SYSID:InvalidActuatorLimits", ...
                "Explicit actuator limits must be inside the full-scale actuator range.");
        end
        end

        function operatingScale = validated_operating_scale(actuatorCfg)
        operatingLimitPercent = actuatorCfg.operatingLimitPercent;

        if ~isnumeric(operatingLimitPercent) || ...
                ~isscalar(operatingLimitPercent) || ...
                ~isfinite(operatingLimitPercent) || ...
                operatingLimitPercent <= 0 || ...
                operatingLimitPercent > 100
            error("SYSID:InvalidActuatorOperatingLimitPercent", ...
                "actuators[].operatingLimitPercent must be finite and inside (0, 100].");
        end

        operatingScale = operatingLimitPercent / 100;
        end

        function [lowerLimit, upperLimit] = calculate_operating_limits( ...
                fullScaleLowerLimit, fullScaleUpperLimit, operatingScale)
        if core.ProjectConfig.is_symmetric_signed_range( ...
                fullScaleLowerLimit, ...
                fullScaleUpperLimit)
            lowerLimit = fullScaleLowerLimit * operatingScale;
            upperLimit = fullScaleUpperLimit * operatingScale;
            return
        end

        lowerLimit = fullScaleLowerLimit;
        upperLimit = fullScaleLowerLimit + ...
            (fullScaleUpperLimit - fullScaleLowerLimit) * operatingScale;
        end

        function tf = is_symmetric_signed_range( ...
                fullScaleLowerLimit, fullScaleUpperLimit)
        fullScaleTolerance = 1.0e-9;
        tf = fullScaleLowerLimit < 0 && ...
            fullScaleUpperLimit > 0 && ...
            abs(fullScaleLowerLimit + fullScaleUpperLimit) <= fullScaleTolerance;
        end

        function limit = round_integer_limit_if_needed(limit, dataType)
        inputDataType = core.InputDataType.canonical_input_data_type(dataType);
        integerDataTypes = [
            "uint8"
            "uint16"
            "uint32"
            "int8"
            "int16"
            "int32"
        ];

        if any(inputDataType == integerDataTypes)
            limit = round(limit);
        end
        end

        function tf = is_absolute_path(pathValue)
        pathText = char(pathValue);
        if ispc
            tf = startsWith(pathText, "\\") || ...
                ~isempty(regexp(pathText, "^[A-Za-z]:[\\/]", "once"));
            return
        end

        tf = startsWith(pathText, filesep);
        end

        function value = normalize_numeric_values(value)
        if isstruct(value)
            names = fieldnames(value);

            for valueIndex = 1:numel(value)
                for nameIndex = 1:numel(names)
                    name = names{nameIndex};
                    value(valueIndex).(name) = ...
                        core.ProjectConfig.normalize_numeric_values( ...
                        value(valueIndex).(name));
                end
            end
            return
        end

        if iscell(value)
            for valueIndex = 1:numel(value)
                value{valueIndex} = core.ProjectConfig.normalize_numeric_values( ...
                    value{valueIndex});
            end
            return
        end

        if isnumeric(value)
            value = cast(value, "double");
        end
        end
    end
end
